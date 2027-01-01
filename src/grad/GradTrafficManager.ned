//
// V2V platooning graduation project (CSE4297, Marmara University)
// Extends Plexe 3.2 (built as a separate library). SPDX-License-Identifier: GPL-2.0-or-later
//

package v2v.grad;

import org.car2x.plexe.mobility.BTraCIBaseTrafficManager;

simple GradTrafficManager extends BTraCIBaseTrafficManager
{
    parameters:
        @class(v2v::GradTrafficManager);
        double platoonInsertTime @unit(s) = default(1s);
        double platoonInsertSpeed @unit(kmph) = default(100kmph);
        int nCars = default(3);                    // cars in platoons (ids 0..nCars-1)
        int platoonSize = default(3);              // cars per platoon
        int platoonLane = default(0);              // 0 = rightmost lane
        string platoonRoute = default("main");     // route id from the .rou.xml
        string platooningVType = default("vtypeauto");
        double platoonInsertPosition @unit(m) = default(20m);   // where the last car starts on the first edge
        double platoonInsertDistance @unit(m) = default(5m);    // gap = headway * speed + distance
        double platoonInsertHeadway @unit(s) = default(0s);
        double platoonLeaderHeadway @unit(s) = default(1.2s);
        double platoonAdditionalDistance @unit(m) = default(0m); // extra space between platoons
        // one extra car that is not in a platoon (gets id nCars)
        bool extraCar = default(false);
        double extraCarInsertTime @unit(s) = default(5s);
        int extraCarLane = default(1);
        double extraCarPosition @unit(m) = default(0m);
        double extraCarSpeed @unit(kmph) = default(100kmph);
        string extraCarRoute = default("main");
}
