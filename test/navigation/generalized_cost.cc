#define BOOST_TEST_MAIN

#include "navigation/algorithm/generalized_cost.hpp"

#include "geometric/coordinate.hpp"
#include "gtfs/dataset.hpp"
#include "gtfs/stop.hpp"
#include "gtfs/trip.hpp"
#include "id/route.hpp"
#include "id/sequence.hpp"
#include "id/service.hpp"
#include "search/stop_to_line_factory.hpp"
#include "timetable/timetable_factory.hpp"

#include <boost/none.hpp>
#include <boost/test/unit_test.hpp>
#include <boost/variant/get.hpp>

#include <cstdint>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

using namespace nepomuk;
using namespace nepomuk::navigation::algorithm;

namespace
{

geometric::WGS84Coordinate coordinate(double longitude, double latitude)
{
    return geometric::WGS84Coordinate(
        geometric::makeLatLonFromDouble<geometric::FixedLongitude>(longitude),
        geometric::makeLatLonFromDouble<geometric::FixedLatitude>(latitude));
}

gtfs::Stop make_stop(gtfs::Dataset &dataset, std::uint64_t id)
{
    auto const name = dataset.dictionary.add_string("stop-" + std::to_string(id));
    return {StopID{id},
            name,
            coordinate(static_cast<double>(id) / 1000.0, 0.0),
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none};
}

gtfs::Trip make_trip(std::uint64_t id, std::uint64_t route)
{
    return {TripID{id},
            RouteID{route},
            ServiceID{0},
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none,
            boost::none};
}

void add_trip(gtfs::Dataset &dataset,
              std::uint64_t trip_id,
              std::uint64_t route_id,
              std::initializer_list<std::pair<std::uint64_t, char const *>> stops)
{
    dataset.trips.push_back(make_trip(trip_id, route_id));

    std::uint64_t sequence = 0;
    for (auto const &entry : stops)
    {
        auto const time = date::Time(entry.second);
        dataset.stop_times.push_back({TripID{trip_id},
                                      time,
                                      time,
                                      StopID{entry.first},
                                      SequenceID{sequence++},
                                      boost::none,
                                      boost::none,
                                      boost::none,
                                      boost::none,
                                      boost::none});
    }
}

struct Network
{
    explicit Network(gtfs::Dataset source)
        : dataset(std::move(source)),
          timetable(timetable::TimeTableFactory::produce(dataset, trip_offsets)),
          stop_to_line(
              search::StopToLineFactory::produce(timetable.num_stops(), timetable.lines()))
    {
    }

    gtfs::Dataset dataset;
    std::vector<std::size_t> trip_offsets;
    timetable::TimeTable timetable;
    search::StopToLine stop_to_line;
};

gtfs::Dataset make_dataset(std::size_t stop_count)
{
    gtfs::Dataset dataset;
    for (std::size_t stop = 0; stop < stop_count; ++stop)
        dataset.stops.push_back(make_stop(dataset, stop));
    dataset.transfers = std::vector<gtfs::Transfer>{
        {StopID{0}, StopID{0}, gtfs::TransferType::LONG, std::uint64_t{0}}};
    return dataset;
}

void check_sequence(Journey const &journey, std::initializer_list<std::uint64_t> expected)
{
    auto const sequence = journey.route_sequence();
    BOOST_REQUIRE_EQUAL(sequence.size(), expected.size());

    auto actual = sequence.begin();
    for (auto const line : expected)
    {
        BOOST_CHECK(*actual == LineID{line});
        ++actual;
    }
}

std::uint32_t seconds(char const *encoded)
{
    return date::Time(encoded).seconds_since_midnight;
}

} // namespace

BOOST_AUTO_TEST_CASE(retains_later_lower_wait_label_when_it_has_lower_generalized_cost)
{
    auto dataset = make_dataset(3);

    // Fast arrival at the hub, but only after a long initial platform wait.
    add_trip(dataset, 0, 0, {{0, "08:10:00"}, {1, "08:15:00"}});
    // Later hub arrival with no initial wait.
    add_trip(dataset, 1, 1, {{0, "08:00:00"}, {1, "08:20:00"}});
    // The fast label catches trip 2; the low-wait label catches trip 3.
    add_trip(dataset, 2, 2, {{1, "08:16:00"}, {2, "08:26:00"}});
    add_trip(dataset, 3, 2, {{1, "08:21:00"}, {2, "08:31:00"}});

    Network network(std::move(dataset));
    DelayOverlay delays;

    auto const earliest = plan_transit_journey(network.timetable,
                                                network.stop_to_line,
                                                StopID{0},
                                                StopID{2},
                                                date::Time("08:00:00"),
                                                delays,
                                                0.0);
    BOOST_REQUIRE(earliest);
    check_sequence(*earliest, {0, 2});
    BOOST_CHECK_EQUAL(earliest->arrival_time.seconds_since_midnight, seconds("08:26:00"));
    BOOST_CHECK_EQUAL(earliest->total_wait, 660u);

    auto const comfortable = plan_transit_journey(network.timetable,
                                                   network.stop_to_line,
                                                   StopID{0},
                                                   StopID{2},
                                                   date::Time("08:00:00"),
                                                   delays,
                                                   2.0);
    BOOST_REQUIRE(comfortable);
    check_sequence(*comfortable, {1, 2});
    BOOST_CHECK_EQUAL(comfortable->arrival_time.seconds_since_midnight, seconds("08:31:00"));
    BOOST_CHECK_EQUAL(comfortable->total_wait, 60u);
    BOOST_CHECK(comfortable->generalized_cost < earliest->arrival_time.seconds_since_midnight +
                                                    2.0 * earliest->total_wait);
}

BOOST_AUTO_TEST_CASE(applies_incoming_delay_to_departure_and_arrival_then_falls_back)
{
    auto dataset = make_dataset(3);
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {1, "08:05:00"}});
    add_trip(dataset, 1, 1, {{1, "08:06:00"}, {2, "08:16:00"}});
    add_trip(dataset, 2, 1, {{1, "08:20:00"}, {2, "08:30:00"}});

    Network network(std::move(dataset));

    DelayOverlay no_delays;
    auto const baseline = plan_transit_journey(network.timetable,
                                                network.stop_to_line,
                                                StopID{0},
                                                StopID{2},
                                                date::Time("08:00:00"),
                                                no_delays,
                                                0.0);
    BOOST_REQUIRE(baseline);
    BOOST_CHECK_EQUAL(baseline->arrival_time.seconds_since_midnight, seconds("08:16:00"));

    DelayOverlay delays;
    delays[LineID{0}][0] = 120;
    auto const delayed = plan_transit_journey(network.timetable,
                                               network.stop_to_line,
                                               StopID{0},
                                               StopID{2},
                                               date::Time("08:00:00"),
                                               delays,
                                               0.0);
    BOOST_REQUIRE(delayed);
    check_sequence(*delayed, {0, 1});
    BOOST_CHECK_EQUAL(delayed->arrival_time.seconds_since_midnight, seconds("08:30:00"));

    BOOST_REQUIRE_EQUAL(delayed->legs.size(), 2u);
    auto const *incoming = boost::get<JourneyLeg::Transit>(&delayed->legs[0]);
    auto const *fallback = boost::get<JourneyLeg::Transit>(&delayed->legs[1]);
    BOOST_REQUIRE(incoming);
    BOOST_REQUIRE(fallback);
    BOOST_CHECK_EQUAL(incoming->departure.seconds_since_epoch, seconds("08:02:00"));
    BOOST_CHECK_EQUAL(incoming->arrival.seconds_since_epoch, seconds("08:07:00"));
    BOOST_CHECK_EQUAL(fallback->departure.seconds_since_epoch, seconds("08:20:00"));
}

BOOST_AUTO_TEST_CASE(considers_a_scheduledly_missed_trip_when_delay_makes_it_feasible)
{
    auto dataset = make_dataset(3);
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {1, "08:05:00"}});
    add_trip(dataset, 1, 1, {{1, "08:04:00"}, {2, "08:14:00"}});
    add_trip(dataset, 2, 1, {{1, "08:20:00"}, {2, "08:30:00"}});

    Network network(std::move(dataset));
    DelayOverlay delays;
    delays[LineID{1}][0] = 120;

    auto const journey = plan_transit_journey(network.timetable,
                                               network.stop_to_line,
                                               StopID{0},
                                               StopID{2},
                                               date::Time("08:00:00"),
                                               delays,
                                               0.0);
    BOOST_REQUIRE(journey);
    BOOST_CHECK_EQUAL(journey->arrival_time.seconds_since_midnight, seconds("08:16:00"));

    auto const *connection = boost::get<JourneyLeg::Transit>(&journey->legs.back());
    BOOST_REQUIRE(connection);
    BOOST_CHECK_EQUAL(connection->departure.seconds_since_epoch, seconds("08:06:00"));
    BOOST_CHECK_EQUAL(connection->arrival.seconds_since_epoch, seconds("08:16:00"));
}

BOOST_AUTO_TEST_CASE(walking_transfer_time_is_not_counted_as_platform_wait)
{
    auto dataset = make_dataset(4);
    dataset.transfers->push_back(
        {StopID{1}, StopID{2}, gtfs::TransferType::LONG, std::uint64_t{300}});
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {1, "08:05:00"}});
    add_trip(dataset, 1, 1, {{2, "08:11:00"}, {3, "08:21:00"}});

    Network network(std::move(dataset));
    DelayOverlay delays;
    auto const journey = plan_transit_journey(network.timetable,
                                               network.stop_to_line,
                                               StopID{0},
                                               StopID{3},
                                               date::Time("08:00:00"),
                                               delays,
                                               1.0);
    BOOST_REQUIRE(journey);
    BOOST_CHECK_EQUAL(journey->arrival_time.seconds_since_midnight, seconds("08:21:00"));
    BOOST_CHECK_EQUAL(journey->total_wait, 60u);
    BOOST_REQUIRE_EQUAL(journey->legs.size(), 3u);

    auto const *transfer = boost::get<JourneyLeg::Transfer>(&journey->legs[1]);
    BOOST_REQUIRE(transfer);
    BOOST_CHECK_EQUAL(transfer->duration, 300u);
}

BOOST_AUTO_TEST_CASE(prefers_fewer_transit_legs_when_costs_tie)
{
    auto dataset = make_dataset(3);
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {2, "08:20:00"}});
    add_trip(dataset, 1, 1, {{0, "08:00:00"}, {1, "08:10:00"}});
    add_trip(dataset, 2, 2, {{1, "08:10:00"}, {2, "08:20:00"}});

    Network network(std::move(dataset));
    DelayOverlay delays;
    auto const journey = plan_transit_journey(network.timetable,
                                               network.stop_to_line,
                                               StopID{0},
                                               StopID{2},
                                               date::Time("08:00:00"),
                                               delays,
                                               1.0);
    BOOST_REQUIRE(journey);
    check_sequence(*journey, {0});
    BOOST_CHECK_EQUAL(journey->transfers, 0u);
}

BOOST_AUTO_TEST_CASE(legacy_interface_matches_existing_earliest_arrival_router)
{
    auto dataset = make_dataset(3);
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {1, "08:20:00"}});

    Network network(std::move(dataset));
    GeneralizedCostRouter generalized(network.timetable, network.stop_to_line);
    navigation::algorithm::TimeTableDijkstra existing(network.timetable, network.stop_to_line);

    auto const expected = existing(date::Time("08:00:00"), StopID{0}, StopID{1});
    auto const actual = generalized(date::Time("08:00:00"), StopID{0}, StopID{1});
    BOOST_REQUIRE(expected);
    BOOST_REQUIRE(actual);
    BOOST_CHECK_EQUAL(actual->departure().seconds_since_epoch,
                      expected->departure().seconds_since_epoch);
    BOOST_CHECK_EQUAL(actual->arrival().seconds_since_epoch, expected->arrival().seconds_since_epoch);
}

BOOST_AUTO_TEST_CASE(invalid_stop_returns_none)
{
    auto dataset = make_dataset(3);
    add_trip(dataset, 0, 0, {{0, "08:00:00"}, {1, "08:20:00"}});

    Network network(std::move(dataset));
    DelayOverlay delays;
    BOOST_CHECK(!plan_transit_journey(network.timetable,
                                      network.stop_to_line,
                                      StopID{99},
                                      StopID{1},
                                      date::Time("08:00:00"),
                                      delays,
                                      1.0));
}
