#ifndef NEPOMUK_NAVIGATION_ALGORITHM_GENERALIZED_COST_HPP_
#define NEPOMUK_NAVIGATION_ALGORITHM_GENERALIZED_COST_HPP_

#include "navigation/algorithm/timetable_dijkstra.hpp"
#include "navigation/routing_algorithm.hpp"
#include "search/stop_to_line.hpp"
#include "timetable/timetable.hpp"

#include "date/time.hpp"
#include "id/line.hpp"
#include "id/stop.hpp"

#include <boost/optional.hpp>
#include <boost/variant/variant.hpp>

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace nepomuk
{
namespace navigation
{
namespace algorithm
{

using DelayOverlay =
    std::unordered_map<LineID, std::unordered_map<std::size_t, std::uint32_t>>;

struct JourneyLeg
{
    struct Transit
    {
        LineID line;
        StopID from_stop;
        StopID to_stop;
        date::UTCTimestamp departure;
        date::UTCTimestamp arrival;
        std::size_t trip_index;
    };

    struct Transfer
    {
        StopID from_stop;
        StopID to_stop;
        std::uint32_t duration;
    };
};

struct Journey
{
    std::vector<boost::variant<JourneyLeg::Transit, JourneyLeg::Transfer>> legs;
    date::Time departure_time;
    date::Time arrival_time;
    std::uint32_t total_wait;
    std::size_t transfers;
    double generalized_cost;

    std::vector<LineID> route_sequence() const;
};

using JourneyLegContainer = boost::variant<JourneyLeg::Transit, JourneyLeg::Transfer>;

enum class RoutingError
{
    InvalidStop
};

class GeneralizedCostRouter : public RoutingAlgorithm
{
  public:
    GeneralizedCostRouter(timetable::TimeTable const &timetable,
                          search::StopToLine const &stop_to_line);

    boost::optional<Route> operator()(date::Time departure,
                                      StopID origin,
                                      StopID destination) const override final;

    boost::optional<Route> operator()(date::Time departure,
                                      std::vector<ADLeg> const &origins,
                                      std::vector<ADLeg> const &destinations) const override final;

    boost::optional<Journey> plan(date::Time departure,
                                  StopID source,
                                  StopID target,
                                  DelayOverlay const &delays,
                                  double wait_weight) const;

  private:
    timetable::TimeTable const &timetable;
    search::StopToLine const &stop_to_line;
    TimeTableDijkstra earliest_arrival;
};

boost::optional<Journey> plan_transit_journey(timetable::TimeTable const &data,
                                              search::StopToLine const &stop_to_line,
                                              StopID source,
                                              StopID target,
                                              date::Time departure_time,
                                              DelayOverlay const &delays,
                                              double wait_weight);

} // namespace algorithm
} // namespace navigation
} // namespace nepomuk

#endif // NEPOMUK_NAVIGATION_ALGORITHM_GENERALIZED_COST_HPP_
