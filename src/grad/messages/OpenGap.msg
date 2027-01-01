//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

import plexe.messages.ManeuverMessage;

namespace v2v;

// leader -> follower: change the CACC gap to the car in front.
// Used to open a gap for a car joining in the middle (PREPARE_GAP).
// spacing <= 0 means: go back to the normal spacing.
// The same message goes to every car behind the gap with keepSpacing=true
// and openerId set: those cars keep their spacing but take the leader
// data for their CACC from the gap opener (a temporary sub-platoon), so
// they slow down with it instead of running into it.
packet OpenGap extends ManeuverMessage {
    double spacing;
    bool keepSpacing = false;
    int openerId = -1;
}
