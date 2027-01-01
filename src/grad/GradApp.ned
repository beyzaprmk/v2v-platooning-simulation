//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

package v2v.grad;

import org.car2x.plexe.apps.GeneralPlatooningApp;

//
// GeneralPlatooningApp + V2V-fed CACC + leave maneuver + gap opening.
// See GradApp.h for the message sequences.
//
simple GradApp extends GeneralPlatooningApp
{
    parameters:
        @class(v2v::GradApp);
        // feed the followers' CACC with received beacons (set false to see what happens without V2V)
        bool feedCaccFromBeacons = default(true);
        // index in the platoon where a joiner goes: >= 1 uses JoinInMiddle (1 = behind the
        // leader), -1 uses Plexe's JoinAtBack
        int joinPosition = default(-1);
        // JoinInMiddle: CACC spacing used by the car behind the gap while the joiner moves in
        double gapSpacing @unit(m) = default(30m);
        // JoinInMiddle: how fast that car grows its spacing (m per second)
        double gapOpenRate @unit(mps) = default(2mps);
        // leave: abort if the leader does not answer within this time
        double leaveTimeout @unit(s) = default(1s);
        // leave: ACC time headway used by the leaving car
        double leaveHeadway @unit(s) = default(1.2s);
}
