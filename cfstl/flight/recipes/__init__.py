"""Hardware bring-up recipes. Run in order before an experiment session.

    test1_connect          radio link + arming
    test2_lighthouse_lock  Lighthouse position lock
    test3_hover            takeoff / hover / land
    test4_waypoint_flight  fly a small manual waypoint loop
    (test5 obstacle flight = run cfstl.flight.waypoint_flight with a pdSTL JSON)

They use the standalone irobot.CrazyflieController from the pinned submodule.
"""
