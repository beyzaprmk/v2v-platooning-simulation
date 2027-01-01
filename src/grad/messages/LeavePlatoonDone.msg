//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

import plexe.messages.ManeuverMessage;

namespace v2v;

// follower -> leader: "I am out of the platoon lane" (VERIFY)
packet LeavePlatoonDone extends ManeuverMessage {
}
