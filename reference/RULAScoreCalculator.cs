using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Numerics;
using UnityEngine;

namespace Ergowatch
{
    class RULAScoreCalculator
    {
		private static readonly int[,,,] TABLE_A = new int[6, 3, 4, 2]
		{
			{
				{ { 1, 2 }, { 2, 2 }, { 2, 3 }, { 3, 3 } }, 
				{ { 2, 2 }, { 2, 2 }, { 3, 3 }, { 3, 3 } }, 
				{ { 2, 3 }, { 3, 3 }, { 3, 3 }, { 4, 4 } } },
			{
				{ { 2, 3 }, { 3, 3 }, { 3, 4 }, { 4, 4 } }, 
				{ { 3, 3 }, { 3, 3 }, { 3, 4 }, { 4, 4 } },
				{ { 3, 4 }, { 4, 4 }, { 4, 4 }, { 5, 5 } } },
			{
				{ { 3, 3 }, { 4, 4 }, { 4, 4 }, { 5, 5 } }, 
				{ { 3, 4 }, { 4, 4 }, { 4, 4 }, { 5, 5 } },
				{ { 4, 4 }, { 4, 4 }, { 4, 5 }, { 5, 5 } } },
			{
				{ { 4, 4 }, { 4, 4 }, { 4, 5 }, { 5, 5 } }, 
				{ { 4, 4 }, { 4, 4 }, { 4, 5 }, { 5, 5 } }, 
				{ { 4, 4 }, { 4, 5 }, { 5, 5 }, { 6, 6 } } },
			{
				{ { 5, 5 }, { 5, 5 }, { 5, 6 }, { 6, 7 } },
				{ { 5, 6 }, { 6, 6 }, { 6, 7 }, { 7, 7 } },
				{ { 6, 6 }, { 6, 7 }, { 7, 7 }, { 7, 8 } } },
			{
				{ { 7, 7 }, { 7, 7 }, { 7, 8 }, { 8, 9 } }, 
				{ { 8, 8 }, { 8, 8 }, { 8, 9 }, { 9, 9 } }, 
				{ { 9, 9 }, { 9, 9 }, { 9, 9 }, { 9, 9 } } },
		};
        private static readonly int[,,] TABLE_B = new int[6, 6, 2]
		{
			{ { 1, 3 }, { 2, 3 }, { 3, 4 }, { 5, 5 }, { 6, 6 }, { 7, 7 } },
			{ { 2, 3 }, { 2, 3 }, { 4, 5 }, { 5, 5 }, { 6, 7 }, { 7, 7 } },
			{ { 3, 3 }, { 3, 4 }, { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 7 } },
			{ { 5, 5 }, { 5, 6 }, { 6, 7 }, { 7, 7 }, { 7, 7 }, { 8, 8 } },
			{ { 7, 7 }, { 7, 7 }, { 7, 8 }, { 8, 8 }, { 8, 8 }, { 8, 8 } },
			{ { 8, 8 }, { 8, 8 }, { 8, 8 }, { 8, 9 }, { 9, 9 }, { 9, 9 } },
		};
        private static readonly int[,] TABLE_C = new int[8, 7] 
		{
			{ 1, 2, 3, 3, 4, 5, 5 },
			{ 2, 2, 3, 4, 4, 5, 5 },
			{ 3, 3, 3, 4, 4, 5, 6 },
			{ 3, 3, 3, 4, 5, 6, 6 },
			{ 4, 4, 4, 5, 6, 7, 7 },
			{ 4, 4, 5, 6, 6, 7, 7 },
			{ 5, 5, 6, 6, 7, 7, 7 },
			{ 5, 5, 6, 7, 7, 7, 7 },
		};

        public static RULAScore ComputeScore(ErgoData data)
        {
			Debug.Log(data.LeftArmAngle);

			// step 1
			int step1aLeft = ComputeStep1a(180 - data.LeftArmAngle);
			int step1aRight = ComputeStep1a(180 - data.RightArmAngle);
			int leftAbducted = 0; //int leftAbducted = ComputeStep1ArmAbducted(data.LeftArmAngle, data.LeftArmAbductionAngle);
			int rightAbducted = 0; //int rightAbducted = ComputeStep1ArmAbducted(data.RightArmAngle, 180 - data.RightArmAbductionAngle);
			int abducted = Math.Max(leftAbducted + rightAbducted, 1);

			int shoulderLeftRaised = ComputeStep1ShoulderRaised(data.LeftShoulderAngle);
			int shoulderRightRaised = ComputeStep1ShoulderRaised(data.RightShoulderAngle);
			int shoulderRaised = Math.Min(shoulderLeftRaised + shoulderRightRaised, 1);

			// TODO arm supported
			int leftUpperArmScore = step1aLeft + leftAbducted + shoulderLeftRaised;
			int rightUpperArmScore = step1aRight + rightAbducted + shoulderRightRaised;

			
			
			//int upperArmScore = Math.Max(step1aLeft, step1aRight) + abducted + shoulderRaised;
			int Step1Left = leftUpperArmScore;
			int Step1Right = rightUpperArmScore;
			int upperArmScore = Math.Max(leftUpperArmScore, rightUpperArmScore);

			
			// step 2
			int step2aLeft = ComputeStep2a(data.LeftElbowAngle);
			int step2aRight = ComputeStep2a(data.RightElbowAngle);
			int outMalusLeft = ComputeStep2out(data.LeftArmAngle, data.LeftElbowAngle, data.LeftArmOutlineAngle);
			int outMalusRight = ComputeStep2out(data.RightArmAngle, data.RightElbowAngle, data.RightArmOutlineAngle);
			int acrossMalusLeft = ComputeStep2across(90 - data.LeftArmMidlineAngle);
			int acrossMalusRight = ComputeStep2across(90 - data.RightArmMidlineAngle);
			int acrossOrOutside = Math.Min(outMalusRight + outMalusLeft + acrossMalusRight + acrossMalusLeft, 1);

			int leftLowerArmScore = step2aLeft + Math.Min(outMalusLeft + acrossMalusLeft, 1);
			int rightLowerArmScore = step2aRight + Math.Min(outMalusRight + acrossMalusRight, 1);
			//int lowerArmScore = Math.Max(step2aLeft, step2aRight) + acrossOrOutside;
			int Step2Left = leftLowerArmScore;
			int Step2Right = rightLowerArmScore;
			int lowerArmScore = Math.Max(leftLowerArmScore, rightLowerArmScore);
	
			// step 3
			int Step3aLeft = ComputeStep3a(data.LeftWristAngle);
			int Step3aRight = ComputeStep3a(data.RightWristAngle);

			// TODO (not) wrist midline
			int wristScore = Math.Max(Step3aLeft, Step3aRight);

			// step 4
			// TODO
			int wristTwistScore = 1;

			// step 5
			int postureScoreA = TABLE_A[upperArmScore - 1, lowerArmScore - 1, wristScore - 1, wristTwistScore - 1];

			// step 6
			// TODO user input
			int muscleUseScore = 0;

			// step 7
			// TODO user input
			int forceLoadScore = (int)data.ExternalLoad;
			//Debug.Log(forceLoadScore);

			// step 8
			int wristArmScore = postureScoreA + muscleUseScore + forceLoadScore;

			// step 9
			int signNeck = data.NeckFrontalAngle >= 90 ? -1 : +1;
			int step9a = ComputeStep9a(signNeck * (data.NeckAngle));
			int neckBending = (90 - data.NeckBendingAngle) >= 9 ? +1 : 0;
			int neckTwisted = 0; // TODO twisted
			int neckScore = step9a + neckBending + neckTwisted;

			
			// ########################################################################

			// step 10
			int step10a = ComputeStep10a(data.TrunkAngle);
			int trunkTwisted = Math.Abs(data.TrunkTwistingAngle) >= 8 ? 1 : 0;
			int trunkBending = Math.Abs(90 - data.TrunkBendingAngle) >= 15 ? 1 : 0;
			int trunkScore = step10a + trunkTwisted + trunkBending;

			// step 11
			// TODO user input
			int legScore = 1;

			// step 12
			int postureScoreB = TABLE_B[neckScore - 1, trunkScore - 1, legScore - 1];

			// step 13
			// muscle score, see step 6

			// step 14
			// force/load score, see step 7

			// step 15
			int neckTrunkLegScore = postureScoreB + muscleUseScore;// + forceLoadScore;

			// scoring
			int rulaScore = TABLE_C[Math.Min(wristArmScore, 8) - 1, Math.Min(neckTrunkLegScore, 7) - 1];

			return new RULAScore(
				rulaScore,
				upperArmScore,
				lowerArmScore,
				wristTwistScore,
				wristScore,
				wristArmScore,
				neckScore,
				trunkScore,
				legScore,
				neckTrunkLegScore,
				leftUpperArmScore,
				rightUpperArmScore,
				leftLowerArmScore,
				rightLowerArmScore,
				Step3aLeft,
				Step3aRight
			);		
		}

		private static int ComputeStep1a(double angle)
		{
			if (angle > 90) return 4;
			else if (angle > 45) return 3;
			else if (angle > 20) return 2;
			else if (angle < -20) return 2;
			else return 1;
		}

		private static int ComputeStep1ShoulderRaised(double angle)
		{
			if (angle >= 97) return 1;
			else return 0;
		}


		private static int ComputeStep1ArmAbducted(double armAngle, double abductionAngle)
		{
			return armAngle < 145 && abductionAngle < 15 ? 1 : 0;
		}

		private static int ComputeStep2a(double angle)
		{
			if (angle > 100) return 2;
			else if (angle < 60) return 2;
			else return 1;
		}

		private static int ComputeStep2out(double armAngle, double elbowAngle, double outAngle)
		{
			// if the arm simply hangs near the body no malus applies
			if (armAngle > 140 && elbowAngle < 40) return 0;

			return (outAngle <= 50) ? 1 : 0;
		}

		private static int ComputeStep2across(double angle)
		{
			if (angle < 0) return 1;
			else return 0;
		}

		private static int ComputeStep3a(double angle)
		{
			const int MARGIN = 20;
			if (angle < (0 + MARGIN)) return 1;
			else if (angle < (15 + MARGIN)) return 2;
			else return 3;
		}

		private static int ComputeStep9a(double angle)
		{
			if (0 <= angle && angle < 15) return 1;
			else if (15 <= angle && angle < 30) return 2;
			else if (angle >= 30) return 3;
			else return 4;
		}

		private static int ComputeStep10a(double angle)
		{
			const int margin = 10;
			if (angle < (5 + margin)) return 1;
			else if (angle < (20 + margin)) return 2;
			else if (angle < 60) return 3;
			else return 4;
		}
	}
}
