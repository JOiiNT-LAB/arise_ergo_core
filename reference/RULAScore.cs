using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace Ergowatch
{
    class RULAScore
    {
        public readonly int rula_score;
        public readonly int UpperArm;
        public readonly int LowerArm;
        public readonly int WristTwist;
        public readonly int Wrist;
        public readonly int WristArm;
        public readonly int Neck;
        public readonly int Trunk;
        public readonly int Leg;
        public readonly int NeckTrunkLeg;
        public readonly int LeftUpperArm;
        public readonly int RightUpperArm;
        public readonly int LeftLowerArm;
        public readonly int RightLowerArm;
        public readonly int LeftWrist;
        public readonly int RightWrist;

        public RULAScore(
            int Full,
            int UpperArm,
            int LowerArm,
            int WristTwist,
            int Wrist,
            int WristArm,
            int Neck,
            int Trunk,
            int Leg,
            int NeckTrunkLeg,
            int LeftUpperArm,
            int RightUpperArm,
            int LeftLowerArm,
            int RightLowerArm,
            int LeftWrist,
            int RightWrist
        )
        {
            this.Full = Full;
            this.UpperArm = UpperArm;
            this.LowerArm = LowerArm;
            this.WristTwist = WristTwist;
            this.Wrist = Wrist;
            this.WristArm = WristArm;
            this.Neck = Neck;
            this.Trunk = Trunk;
            this.Leg = Leg;
            this.NeckTrunkLeg = NeckTrunkLeg;
            this.LeftUpperArm = LeftUpperArm;
            this.RightUpperArm = RightUpperArm;
            this.LeftLowerArm = LeftLowerArm;
            this.RightLowerArm = RightLowerArm;
            this.LeftWrist = LeftWrist;
            this.RightWrist = RightWrist;
        }
    }
}
