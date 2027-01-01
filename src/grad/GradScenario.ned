//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

package v2v.grad;

import org.car2x.plexe.scenarios.ManeuverScenario;

//
// All demo maneuvers in one scenario. An action runs only if its id / time is set.
// Vehicle ids: platoon cars are 0..nCars-1 (0 = leader), the extra car is nCars.
//
simple GradScenario extends ManeuverScenario
{
    parameters:
        @class(v2v::GradScenario);
        // join (at the back, or in the middle if appl.joinPosition >= 1)
        int joinerId = default(-1);
        double joinAt @unit(s) = default(15s);
        // leave
        int leaveId = default(-1);
        double leaveAt @unit(s) = default(20s);
        int leaveLane = default(1);
        string leaveExitEdge = default("");      // e.g. "offramp"
        // merge: leader of the second platoon starts MergeAtBack
        int mergeLeaderId = default(-1);
        double mergeAt @unit(s) = default(10s);
        // joint lane change of platoon 0
        double platoonLaneChangeAt @unit(s) = default(-1s);
        int platoonLaneChangeTo = default(0);
        // platoon 0 leaves the highway
        double platoonExitAt @unit(s) = default(-1s);
        string platoonExitEdge = default("offramp");
        // emergency braking of the leader of platoon 0
        double leaderBrakeAt @unit(s) = default(-1s);
        double leaderBrakeDeceleration @unit(mpsps) = default(6mpsps);
}
