//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

import plexe.messages.ManeuverMessage;

namespace v2v;

// follower -> leader: "I want to leave the platoon" (REQUEST)
packet LeavePlatoonRequest extends ManeuverMessage {
    // lane the leaving vehicle will move to
    int leaveLane;
}
