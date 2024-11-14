using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace Ergowatch
{
    class ErgoData
    {
        public readonly double LeftArmAngle;
        public readonly double RightArmAngle;
        public readonly double LeftArmAbductionAngle;
        public readonly double RightArmAbductionAngle;
        public readonly double LeftElbowAngle;
        public readonly double RightElbowAngle;
        public readonly double LeftWristAngle;
        public readonly double RightWristAngle;
        public readonly double NeckAngle;
        public readonly double NeckFrontalAngle;
        public readonly double NeckBendingAngle;
        public readonly double TrunkAngle;
        public readonly double TrunkBendingAngle;
        public readonly double TrunkTwistingAngle;
        public readonly double RightArmOutlineAngle;
        public readonly double RightArmMidlineAngle;
        public readonly double LeftArmOutlineAngle;
        public readonly double LeftArmMidlineAngle;
        public readonly double RightShoulderAngle;
        public readonly double LeftShoulderAngle;
        public readonly double RightLegAngle;
        public readonly double LeftLegAngle;
        public readonly double RightKneeAngle;
        public readonly double LeftKneeAngle;
        public readonly double ExternalLoad;
        public readonly double Speed;

        public ErgoData(
            double LeftArmAngle,
            double RightArmAngle,
            double LeftArmAbductionAngle,
            double RightArmAbductionAngle,
            double LeftElbowAngle,
            double RightElbowAngle,
            double LeftWristAngle,
            double RightWristAngle,
            double NeckAngle,
            double NeckFrontalAngle,
            double NeckBendingAngle,
            double TrunkAngle,
            double TrunkBendingAngle,
            double TrunkTwistingAngle,
            double RightArmOutlineAngle,
            double RightArmMidlineAngle,
            double LeftArmOutlineAngle,
            double LeftArmMidlineAngle,
            double RightShoulderAngle,
            double LeftShoulderAngle,
            double RightLegAngle,
            double LeftLegAngle,
            double RightKneeAngle,
            double LeftKneeAngle,
            double ExternalLoad,
            double Speed
        )
        {
            this.LeftArmAngle = LeftArmAngle;
            this.RightArmAngle = RightArmAngle;
            this.LeftArmAbductionAngle = LeftArmAbductionAngle;
            this.RightArmAbductionAngle = RightArmAbductionAngle;
            this.LeftElbowAngle = LeftElbowAngle;
            this.RightElbowAngle = RightElbowAngle;
            this.LeftWristAngle = LeftWristAngle;
            this.RightWristAngle = RightWristAngle;
            this.NeckAngle = NeckAngle;
            this.NeckFrontalAngle = NeckFrontalAngle;
            this.NeckBendingAngle = NeckBendingAngle;
            this.TrunkAngle = TrunkAngle;
            this.TrunkBendingAngle = TrunkBendingAngle;
            this.TrunkTwistingAngle = TrunkTwistingAngle;
            this.RightArmOutlineAngle = RightArmOutlineAngle;
            this.RightArmMidlineAngle = RightArmMidlineAngle;
            this.LeftArmOutlineAngle = LeftArmOutlineAngle;
            this.LeftArmMidlineAngle = LeftArmMidlineAngle;
            this.RightShoulderAngle = RightShoulderAngle;
            this.LeftShoulderAngle = LeftShoulderAngle;
            this.RightLegAngle = RightLegAngle;
            this.LeftLegAngle = LeftLegAngle;
            this.RightKneeAngle = RightKneeAngle;
            this.LeftKneeAngle = LeftKneeAngle;
            this.ExternalLoad = ExternalLoad;
            this.Speed = Speed;
        }
    }
}
