using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using UnityEngine.UI;

public class ErgoDataCalculator : MonoBehaviour
{
    public void ErgoDataCalculatorMio()
    {

        // Calculate the normals to the human body axes
        var nSagittal = ShoulderRight.transform.position - ShoulderLeft.transform.position;
        var nTransverse = SpineChest.transform.position - Pelvis.transform.position;
        var nFrontal = Vector3.Cross(nSagittal, nTransverse);

        // Calculate vectors between joints
        var vPelvisSpineChest = Neck.transform.position - Pelvis.transform.position;
        var vNeckHead = Head.transform.position - Neck.transform.position;
        var vNeckShoulderRight = ShoulderRight.transform.position - Neck.transform.position;
        var vShoulderRightElbowRight = ElbowRight.transform.position - ShoulderRight.transform.position;
        var vElbowRightWristRight = HandRight.transform.position - ElbowRight.transform.position;
        var vNeckShoulderLeft = ShoulderLeft.transform.position - Neck.transform.position;
        var vShoulderLeftElbowLeft = ElbowLeft.transform.position - ShoulderLeft.transform.position;
        var vElbowLeftWristLeft = WristLeft.transform.position - ElbowLeft.transform.position;
        var vWristRightHandRight = HandRight.transform.position - WristRight.transform.position;
        var vWristLeftHandLeft = HandLeft.transform.position - WristLeft.transform.position;
        var vShoulderRightShoulderLeft = ShoulderLeft.transform.position - ShoulderRight.transform.position;
        var vShoulderLeftShoulderRight = ShoulderRight.transform.position - ShoulderLeft.transform.position;
        var vHipLeftHipRight = HipRight.transform.position - HipLeft.transform.position;
        var vShoulderRightWristRight = WristRight.transform.position - ShoulderRight.transform.position;
        var vShoulderLeftWristLeft = WristLeft.transform.position - ShoulderLeft.transform.position;
        var vNeckWristRight = WristRight.transform.position - Neck.transform.position;
        var vNeckWristLeft = WristLeft.transform.position - Neck.transform.position;
        var vHipKneeRight = HipRight.transform.position - KneeRight.transform.position;
        var vHipKneeLeft = HipLeft.transform.position - KneeLeft.transform.position;
        var vKneeAnkleRight = KneeRight.transform.position - AnkleRight.transform.position;
        var vKneeAnkleLeft = KneeLeft.transform.position - AnkleLeft.transform.position;

        // Upper arm
        var leftArmAngle = Angle(vShoulderLeftElbowLeft, vPelvisSpineChest);
        var rightArmAngle = Angle(vShoulderRightElbowRight, vPelvisSpineChest);

        // Upper arm abduction
        var rightArmAbductionAngle = Angle(
            ProjectVectorOnPlane(vShoulderRightElbowRight, nTransverse),
            vShoulderRightShoulderLeft
        );
        var leftArmAbductionAngle = Angle(
            ProjectVectorOnPlane(vShoulderLeftElbowLeft, nTransverse),
            vShoulderRightShoulderLeft
        );

        // Shoulder raised
        var rightShoulderAngle = Angle(vNeckShoulderLeft, vPelvisSpineChest);
        var leftShoulderAngle = Angle(vNeckShoulderRight, vPelvisSpineChest);

        // Lower arm position
        var rightElbowAngle = Angle(vShoulderRightElbowRight, vElbowRightWristRight);
        var leftElbowAngle = Angle(vShoulderLeftElbowLeft, vElbowLeftWristLeft);

        // IF ARM IS WORKING ACROSS MIDLINE OR OUT TO SIDE OF BODY
        //Per vedere se sto lavorando 'out of the body' calcolo vettore spalla-polso, lo proietto sul piano trasverso, calcolo angolo con spalle e traggo le conclusioni
        //Per vedere se sono oltre la linea mediana del corpo calcolo vettore spineshoulder - polso, proietto sul piano trasverso, calcolo angolo con spalle e traggo le conclusioni
        var rightArmOutlineAngle = Angle(
            ProjectVectorOnPlane(vShoulderRightWristRight, nTransverse),
            ProjectVectorOnPlane(vShoulderLeftShoulderRight, nTransverse)
        );
        var rightArmMidlineAngle = Angle(
            ProjectVectorOnPlane(vNeckWristRight, nTransverse),
            ProjectVectorOnPlane(vShoulderLeftShoulderRight, nTransverse)
        );
        var leftArmOutlineAngle = Angle(
            ProjectVectorOnPlane(vShoulderLeftWristLeft, nTransverse),
            ProjectVectorOnPlane(vShoulderRightShoulderLeft, nTransverse)
        );
        var leftArmMidlineAngle = Angle(
            ProjectVectorOnPlane(vNeckWristLeft, nTransverse),
            ProjectVectorOnPlane(vShoulderRightShoulderLeft, nTransverse)
        );

        // Wrist position
        var rightWristAngle = Angle(vWristRightHandRight, vElbowRightWristRight);
        var leftWristAngle = Angle(vWristLeftHandLeft, vElbowLeftWristLeft);

        // Neck position
        var neckAngle = Angle(vPelvisSpineChest, vNeckHead);
        var neckFrontalAngle = Angle(vNeckHead, nFrontal);
        var neckBendingAngle = Angle(
            ProjectVectorOnPlane(vNeckHead, nSagittal),
            vNeckHead
        );

        // Trunk position
        var nFloor = new Vector3(0, 1, 0);
        var trunkAngle = Angle(vPelvisSpineChest, nFloor);
        var trunkBendingAngle = Angle(vShoulderRightShoulderLeft, nFloor);
        var trunkTwistingAngle = Angle(
            ProjectVectorOnPlane(vHipLeftHipRight, nTransverse),
            ProjectVectorOnPlane(vShoulderRightShoulderLeft, nTransverse)
        );

        // Leg positioin
        var rightLegAngle = Angle(vPelvisSpineChest, vHipKneeRight);
        var leftLegAngle = Angle(vPelvisSpineChest, vHipKneeLeft);

        // Knee angle
        var rightKneeAngle = Angle(vHipKneeRight, vKneeAnkleRight);
        var leftKneeAngle = Angle(vHipKneeLeft, vKneeAnkleLeft);

        // No load
        var externalLoad = 0;

        // velocit� hip joint per valutare se si � in movimento o si � fermi
        var PelvisDiff = Pelvis.transform.position - PelvisPrecedente;

        var pelvisSpeed = Math.Sqrt(Math.Pow(PelvisDiff[0] * 1000, 2) + Math.Pow(PelvisDiff[2] * 1000, 2));
        PelvisPrecedente = Pelvis.transform.position;

        ErgoDataValues[0] = leftArmAngle;
        ErgoDataValues[1] = rightArmAngle;
        ErgoDataValues[2] = leftArmAbductionAngle;
        ErgoDataValues[3] = rightArmAbductionAngle;
        ErgoDataValues[4] = leftElbowAngle;
        ErgoDataValues[5] = rightElbowAngle;
        ErgoDataValues[6] = leftWristAngle;
        ErgoDataValues[7] = rightWristAngle;
        ErgoDataValues[8] = neckAngle;
        ErgoDataValues[9] = neckFrontalAngle;
        ErgoDataValues[10] = neckBendingAngle;
        ErgoDataValues[11] = trunkAngle;
        ErgoDataValues[12] = trunkBendingAngle;
        ErgoDataValues[13] = trunkTwistingAngle;
        ErgoDataValues[14] = rightArmOutlineAngle;
        ErgoDataValues[15] = rightArmMidlineAngle;
        ErgoDataValues[16] = leftArmOutlineAngle;
        ErgoDataValues[17] = leftArmMidlineAngle;
        ErgoDataValues[18] = rightShoulderAngle;
        ErgoDataValues[19] = leftShoulderAngle;
        ErgoDataValues[20] = rightLegAngle;
        ErgoDataValues[21] = leftLegAngle;
        ErgoDataValues[22] = rightKneeAngle;
        ErgoDataValues[23] = leftKneeAngle;
        ErgoDataValues[24] = externalLoad;
        ErgoDataValues[25] = pelvisSpeed;

    }


}
