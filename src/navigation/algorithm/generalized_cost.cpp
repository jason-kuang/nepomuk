#include "navigation/algorithm/generalized_cost.hpp"

#include <boost/variant/get.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <utility>
#include <vector>

namespace nepomuk
{
namespace navigation
{
namespace algorithm
{

namespace
{

struct Label
{
    StopID stop;
    date::Time arrival;
    std::uint32_t wait;
    std::size_t transit_legs;
    std::vector<JourneyLegContainer> legs;
};

bool dominates(Label const &lhs, Label const &rhs)
{
    return lhs.arrival.seconds_since_midnight <= rhs.arrival.seconds_since_midnight &&
           lhs.wait <= rhs.wait && lhs.transit_legs <= rhs.transit_legs;
}

std::uint32_t delay_for(DelayOverlay const &delays, LineID line, std::size_t trip_index)
{
    auto const line_delays = delays.find(line);
    if (line_delays == delays.end())
        return 0;

    auto const trip_delay = line_delays->second.find(trip_index);
    return trip_delay == line_delays->second.end() ? 0 : trip_delay->second;
}

date::UTCTimestamp as_timestamp(date::Time time)
{
    return date::UTCTimestamp{time.seconds_since_midnight};
}

} // namespace

std::vector<LineID> Journey::route_sequence() const
{
    std::vector<LineID> result;
    for (auto const &leg : legs)
    {
        auto const *transit = boost::get<JourneyLeg::Transit>(&leg);
        if (transit)
            result.push_back(transit->line);
    }
    return result;
}

GeneralizedCostRouter::GeneralizedCostRouter(timetable::TimeTable const &time_table,
                                             search::StopToLine const &line_lookup)
    : RoutingAlgorithm(time_table.lines()),
      timetable(time_table),
      stop_to_line(line_lookup),
      earliest_arrival(time_table, line_lookup)
{
}

boost::optional<Route> GeneralizedCostRouter::operator()(date::Time const departure,
                                                         StopID const origin,
                                                         StopID const destination) const
{
    return earliest_arrival(departure, origin, destination);
}

boost::optional<Route>
GeneralizedCostRouter::operator()(date::Time const departure,
                                  std::vector<ADLeg> const &origins,
                                  std::vector<ADLeg> const &destinations) const
{
    return earliest_arrival(departure, origins, destinations);
}

boost::optional<Journey> GeneralizedCostRouter::plan(date::Time const departure,
                                                     StopID const source,
                                                     StopID const target,
                                                     DelayOverlay const &delays,
                                                     double const wait_weight) const
{
    if (source.base() >= timetable.num_stops() || target.base() >= timetable.num_stops())
        return boost::none;

    std::vector<std::vector<Label>> frontiers(timetable.num_stops());
    std::deque<Label> pending;

    auto retain = [&](Label candidate) {
        auto &frontier = frontiers[candidate.stop.base()];
        if (std::any_of(frontier.begin(), frontier.end(), [&](Label const &current) {
                return dominates(current, candidate);
            }))
            return;

        frontier.erase(std::remove_if(frontier.begin(),
                                      frontier.end(),
                                      [&](Label const &current) {
                                          return dominates(candidate, current);
                                      }),
                       frontier.end());
        frontier.push_back(candidate);
        pending.push_back(std::move(candidate));
    };

    retain(Label{source, departure, 0, 0, {}});

    while (!pending.empty())
    {
        auto label = std::move(pending.front());
        pending.pop_front();

        for (auto const transfer : timetable.transfers(label.stop))
        {
            Label next = label;
            next.stop = transfer.stop_id;
            next.arrival = label.arrival + transfer.duration;
            next.legs.push_back(
                JourneyLeg::Transfer{label.stop, transfer.stop_id, transfer.duration});
            retain(std::move(next));
        }

        for (auto const neighbor : timetable.stops(timetable.station(label.stop)))
        {
            if (neighbor == label.stop)
                continue;

            Label next = label;
            next.stop = neighbor;
            next.arrival = label.arrival + 120;
            next.legs.push_back(JourneyLeg::Transfer{label.stop, neighbor, 120});
            retain(std::move(next));
        }

        for (auto const line_id : stop_to_line(label.stop))
        {
            auto const &line = timetable.line(line_id);
            for (std::size_t trip_index = 0; trip_index < line.trip_count(); ++trip_index)
            {
                auto const delay = delay_for(delays, line_id, trip_index);
                auto const ready_seconds = label.arrival.seconds_since_midnight;
                auto const scheduled_ready =
                    date::Time{ready_seconds > delay ? ready_seconds - delay : 0};
                auto const trip = line.get(label.stop, scheduled_ready, trip_index);
                if (!trip)
                    continue;

                auto const effective_departure = trip->departure + delay;
                if (effective_departure < label.arrival)
                    continue;

                auto stop = trip->stop_range.begin();
                auto duration = trip->duration_range.begin();
                if (stop == trip->stop_range.end() || duration == trip->duration_range.end())
                    continue;

                auto arrival = effective_departure;
                ++stop;
                ++duration;
                for (; stop != trip->stop_range.end() && duration != trip->duration_range.end();
                     ++stop, ++duration)
                {
                    arrival = arrival + *duration;

                    Label next = label;
                    next.stop = *stop;
                    next.arrival = arrival;
                    next.wait += effective_departure - label.arrival;
                    ++next.transit_legs;
                    next.legs.push_back(JourneyLeg::Transit{line_id,
                                                            label.stop,
                                                            *stop,
                                                            as_timestamp(effective_departure),
                                                            as_timestamp(arrival),
                                                            trip_index});
                    retain(std::move(next));
                }
            }
        }
    }

    auto const &destination = frontiers[target.base()];
    if (destination.empty())
        return boost::none;

    auto const better = [wait_weight](Label const &lhs, Label const &rhs) {
        auto const lhs_cost = lhs.arrival.seconds_since_midnight + wait_weight * lhs.wait;
        auto const rhs_cost = rhs.arrival.seconds_since_midnight + wait_weight * rhs.wait;
        if (std::fabs(lhs_cost - rhs_cost) > std::numeric_limits<double>::epsilon())
            return lhs_cost < rhs_cost;
        if (lhs.transit_legs != rhs.transit_legs)
            return lhs.transit_legs < rhs.transit_legs;
        return lhs.arrival < rhs.arrival;
    };

    auto const best = std::min_element(destination.begin(), destination.end(), better);

    Journey result;
    result.legs = best->legs;
    result.departure_time = departure;
    for (auto const &leg : result.legs)
    {
        auto const *transit = boost::get<JourneyLeg::Transit>(&leg);
        if (transit)
        {
            result.departure_time = date::Time{transit->departure.seconds_since_epoch};
            break;
        }
    }
    result.arrival_time = best->arrival;
    result.total_wait = best->wait;
    result.transfers = best->transit_legs == 0 ? 0 : best->transit_legs - 1;
    result.generalized_cost =
        best->arrival.seconds_since_midnight + wait_weight * static_cast<double>(best->wait);
    return result;
}

boost::optional<Journey> plan_transit_journey(timetable::TimeTable const &data,
                                              search::StopToLine const &stop_to_line,
                                              StopID const source,
                                              StopID const target,
                                              date::Time const departure_time,
                                              DelayOverlay const &delays,
                                              double const wait_weight)
{
    return GeneralizedCostRouter(data, stop_to_line)
        .plan(departure_time, source, target, delays, wait_weight);
}

} // namespace algorithm
} // namespace navigation
} // namespace nepomuk
