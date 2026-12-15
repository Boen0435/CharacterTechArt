from gettext import translation
from importlib.metadata import distribution

import maya.cmds as mc
import maya.api.OpenMaya as om


def setupTwistJointChain(startJoint,
                         endJoint=None,
                         twistJointCount=3,
                         twistAxis= (1,0,0),
                         upAxis= (0,1,0)):
    if not endJoint:
        childrenJoints = mc.listRelatives(startJoint, children=True, type= "joint")

        if childrenJoints:
            endJoint = childrenJoints[0]

    if not mc.ls(endJoint):
        raise RuntimeError(f"Cannot find a valid joint chain start with {startJoint}")

    #create twist  joints
    twistJoints = []
    for index in range(twistJointCount):
        twistJointName = startJoint.lstrip("JO") + f"Twist{index}"
        twistJoint = mc.createNode("joint", name=twistJointName)
        twistJoints.append(twistJoint)
        mc.parent(twistJoint, startJoint)
        mc.matchTransform(twistJoint, startJoint)

    jointChainLength = (om.MVector(mc.xform(endJoint, translation=True, query=True, worldSpace=True)) - om.MVector(
                    mc.xform(startJoint, translation=True, query=True, worldSpace=True))).length()

    # create offset between the last twist joint and end joint: this is used for skinweights transfer
    offsetRatio = 0.02
    jointChainLength *= (1 - offsetRatio)
    distributionDistance = jointChainLength / twistJointCount

    for index, twistJoint in enumerate(twistJoints):
        translation = distributionDistance * om.MVector(twistAxis) * (index + 1)
        mc.setAttr(f"{twistJoint}.translate", *translation)
        mc.setAttr(f"{twistJoint}.radius", 2.0)


    # setup twist basis joint group
    twistBasisJoint = mc.joint(name=startJoint.lstrip("JO") + "TwistBasis1")
    mc.parent(twistBasisJoint, startJoint)
    mc.matchTransform(twistBasisJoint,startJoint)
    mc.setAttr(f"{twistBasisJoint}.radius", 0.5)
    mc.select(twistBasisJoint)
    twistValueJoint = mc.joint(name=startJoint.lstrip("JO") + "TwistValue1")
    mc.aimConstraint(endJoint, twistValueJoint,
                     aimVector=twistAxis,
                     upVector=upAxis,
                     worldUpType="objectrotation",
                     worldUpObject=endJoint,
                     worldUpVector=upAxis,
                     maintainOffset=False)

    # create twist offest joint
    mc.select(twistBasisJoint)
    twistOffsetJoint = mc.joint(name=startJoint.lstrip("JO") + "TwistOffs1")

    # use
    orientConstraint = mc.orientConstraint(twistValueJoint, twistJoints[-1], maintainOffset=False)[0]
    mc.setAttr(f"{orientConstraint}.interpType", 2)

    weightUnit = 1.0 / twistJointCount
    for index in range(twistJointCount - 1):
        orientConstraint = mc.orientConstraint(twistOffsetJoint,
                                               twistValueJoint,
                                               twistJoints[index],
                                               maintainOffset=False,
                                               weight=1)[0]
        mc.setAttr(f"{orientConstraint}.interpType", 2)
        mc.setAttr(f"{orientConstraint}.{twistOffsetJoint}W0", 1 - (weightUnit * (index + 1)))
        mc.setAttr(f"{orientConstraint}.{twistValueJoint}W1", (weightUnit * (index + 1)))

    return twistJoints



def setupCounterTwistJointChain(startJoint, endJoint=None, twistJointCount=3,
                                twistAxis=(1, 0, 0),
                                upAxis=(0, 1, 0)):
    """
        Twist Joint Chain: By distributing the rotation across multiple helper joints along the chain, it can help to preserve the volume
        Used to solve the "candy wrapper" effect that the linear skinning gives when twisting along the joint axis
        * The twisting is driven by the startJoint compared to function "setupTwistJointChain" which the twisting is driven by endJoint
    Args:
        startJoint (str): parent joint name of the joint chain
        endJoint (str, optional): child joint name of the joint chain
        twistJointCount (int, optional): number of helper joints distributed along the chain
        twistAxis (MVector, optional): twist axis of the driving joint
        upAxis (MVector, optional): up axis

    Raises:
        Exception: Cannot find the end joint or Cannot find the parent joint for the startJoint

    Returns:
        Return all the newly created joints
    """
    if not endJoint:
        childrenJoints = mc.listRelatives(startJoint, children=True, type='joint')
        if childrenJoints:
            endJoint = childrenJoints[0]

    if not mc.ls(endJoint):
        raise Exception('Cannot find a valid joint chain start with {0}'.format(startJoint))

    # --------------------------------------------------
    # 创建UpperArm Twist Joints
    # --------------------------------------------------

    twistJoints = []

    for index in range(twistJointCount):

        twistJointName = (
            startJoint.removeprefix("JO")
            + f"Twist{index}"
        )

        # 防止在旧节点上再次执行
        if mc.objExists(twistJointName):
            raise RuntimeError(
                f"Twist joint already exists: {twistJointName}"
            )

        # 直接创建为startJoint的子关节
        twistJoint = mc.createNode(
            "joint",
            name=twistJointName,
            parent=startJoint
        )

        # 清零局部变换
        # 这样它的方向会继承UpperArm方向
        mc.setAttr(
            f"{twistJoint}.translate",
            0, 0, 0
        )

        mc.setAttr(
            f"{twistJoint}.rotate",
            0, 0, 0
        )

        mc.setAttr(
            f"{twistJoint}.jointOrient",
            0, 0, 0
        )

        mc.setAttr(
            f"{twistJoint}.radius",
            2.0
        )

        twistJoints.append(twistJoint)

    # --------------------------------------------------
    # 获取LowerArm相对于UpperArm的真实局部方向
    # --------------------------------------------------

    endJointLocalPosition = om.MVector(
        mc.getAttr(
            f"{endJoint}.translate"
        )[0]
    )

    # UpperArm长度
    jointChainLength = (
        endJointLocalPosition.length()
    )

    # UpperArm指向LowerArm的局部方向
    jointChainDirection = (
        endJointLocalPosition.normal()
    )

    # 在Shoulder附近保留2%距离
    offsetRatio = 0.02
    offset = jointChainLength * offsetRatio

    distributionDistance = (
        jointChainLength - offset
    ) / twistJointCount

    # --------------------------------------------------
    # 沿真实UpperArm方向摆放
    # --------------------------------------------------

    for index, twistJoint in enumerate(twistJoints):

        distance = (
            offset
            + distributionDistance * index
        )

        translation = (
            jointChainDirection * distance
        )

        mc.setAttr(
            f"{twistJoint}.translate",
            translation.x,
            translation.y,
            translation.z
        )

        print(
            twistJoint,
            "position:",
            mc.getAttr(
                f"{twistJoint}.translate"
            )[0]
        )


    # setup counterTwist joint with aim constraint
    mc.select(clear=True)
    twistBasisJointName = startJoint.lstrip('JO') + 'TwistBasis1'
    twistBasisJoint = mc.joint(name=twistBasisJointName)
    mc.setAttr('{0}.radius'.format(twistBasisJointName), 0.5)
    mc.parent(twistBasisJoint, startJoint)
    mc.matchTransform(twistBasisJoint, startJoint)
    # create up object to lock the rotation of the first twist joint
    mc.select(cl=True)
    upJoint = mc.joint(name=startJoint.lstrip('JO') + 'TwistUp1')
    mc.setAttr('{0}.radius'.format(upJoint), 1)
    mc.matchTransform(upJoint, startJoint)
    # mc.delete(mc.parentConstraint(startJoint, upJoint, mo=False, weight=True))
    # move up the locator along the up axis by 0.05 unit at local space
    mc.parent(upJoint, startJoint)

    mc.setAttr('{0}.translate'.format(upJoint), *(om.MVector(upAxis) * 5))

    # parent upJoint to startJoint's parent node if exists
    startJointParent = mc.listRelatives(startJoint, parent=True, type='joint')

    if not startJointParent:
        raise Exception('Fialed to find the parent joint for startJoint: {0}'.format(startJoint))

    startJointParent = startJointParent[0]
    mc.parent(upJoint, startJointParent)

    mc.aimConstraint(endJoint, twistBasisJoint, aimVector=twistAxis, upVector=upAxis,
                     worldUpType='object', worldUpObject=upJoint)
    # create joint used to store the actual twist value: This is from Axel's prototype.
    mc.select(twistBasisJoint)
    twistValueJoint = mc.joint(name=startJoint.lstrip('JO') + 'TwistValue1')
    mc.aimConstraint(endJoint, twistValueJoint, aimVector=twistAxis, upVector=upAxis,
                     worldUpType='objectrotation', worldUpObject=startJoint, worldUpVector=upAxis)
    # create twist offset joint
    mc.select(twistBasisJoint)
    twistOffsetJoint = mc.joint(name=startJoint.lstrip('JO') + 'BasisOffset1')

    # use orient constraint to distribute the twisting along the joint chain.
    orientConstraint = mc.orientConstraint(twistOffsetJoint, twistValueJoint, twistJoints[0], mo=False, weight=1)[0]
    # set orientConstraint interp Type to shortest
    mc.setAttr('{0}.interpType'.format(orientConstraint), 2)
    mc.setAttr('{0}.{1}W0'.format(orientConstraint, twistOffsetJoint), 0.9)
    mc.setAttr('{0}.{1}W1'.format(orientConstraint, twistValueJoint), 0.1)
    weightUnit = 1.0 / (twistJointCount)
    for index in range(1, twistJointCount):
        orientConstraint = mc.orientConstraint(twistOffsetJoint, twistValueJoint,
                                               twistJoints[index], mo=False, weight=1)[0]
        # set orientConstraint interp Type to shortest
        mc.setAttr('{0}.interpType'.format(orientConstraint), 2)
        mc.setAttr('{0}.{1}W0'.format(orientConstraint, twistOffsetJoint), (1 - weightUnit * index))
        mc.setAttr('{0}.{1}W1'.format(orientConstraint, twistValueJoint), weightUnit * index)

    # return all the dependencies
    return twistJoints, upJoint, twistBasisJoint