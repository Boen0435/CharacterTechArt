import math
from gettext import translation

import maya.api.OpenMaya as om
import maya.cmds as mc


class MuscleJointGroup:
    def __init__(self,
                 muscleName="Muscle",
                 muscleLength=5.0,
                 compressionFactor=0.5,
                 stretchFactor=1.5,
                 stretchOffset=None,
                 compressionOffset=None):
        """
        A joint-based muscle rig system inspired by techniques used in *God of War: Ragnarök*.

        This class represents a systematic joint-based rig designed to align with the curved fiber
        structure of anatomical muscles. It supports dynamic deformation behavior based on stretch
        and compression while maintaining volume preservation. The system is ideal for simulating
        realistic muscle behavior in character rigs by driving scale or position of intermediate joints
        based on fiber length changes.

        :param muscleName: (str) The name of the muscle group.
        :param muscleLength: (float) The original/rest length of the muscle.
        :param compressionFactor: (float) The amount of compression deformation applied (scale multiplier).
        :param stretchFactor: (float) The amount of stretch deformation applied (scale multiplier).
        :param stretchOffset: (float or None) Optional offset applied when the muscle is stretched.
        :param compressionOffset: (float or None) Optional offset applied when the muscle is compressed.

        """
        self.muscleName = muscleName
        self.muscleLength = muscleLength
        self.compressionFactor = compressionFactor
        self.stretchFactor = stretchFactor
        self.stretchOffset = stretchOffset
        self.compressionOffset = compressionOffset
        self.muscleOrigin = None
        self.muscleInsertion = None
        self.muscleBase = None
        self.muscleTip = None
        self.muscleDriver = None
        self.mainPointConstraint = None
        self.mainAimConstraint = None
        self.muscleOffset = None
        self.muscleJoint = None

        # edit mode
        self.insertionLoc = None
        self.originLoc = None
        self.centerLoc = None
        self.pointConstraintsEdit = []
        # creation
        self.create()
        self.edit()

    @staticmethod
    def createJoint(jointName, parent=None, radius=1.0):
        jnt = mc.createNode("joint", name=jointName)
        mc.setAttr('{0}.radius'.format(jnt), radius)
        if parent:
            mc.parent(jnt, parent)
            mc.setAttr('{0}.t'.format(jnt), 0, 0, 0)
            mc.setAttr('{0}.r'.format(jnt), 0, 0, 0)
            mc.setAttr('{0}.jo'.format(jnt), 0, 0, 0)
        return jnt

    def create(self):
        """ construct muscle joint group"""
        self.muscleOrigin = self.createJoint('{0}_muscleOrigin'.format(self.muscleName))

        self.muscleInsertion = self.createJoint('{0}_muscleInsertion'.format(self.muscleName))

        mc.setAttr('{0}.tx'.format(self.muscleInsertion), self.muscleLength)
        # use Y axis as aim axis
        mc.delete(mc.aimConstraint(self.muscleInsertion, self.muscleOrigin, aimVector=[0, 1, 0], upVector=[1, 0, 0],
                                   worldUpType='scene', offset=[0, 0, 0], weight=1))

        self.muscleBase = self.createJoint('{0}_muscleBase'.format(self.muscleName), radius=0.5)
        mc.pointConstraint(self.muscleOrigin, self.muscleBase, maintainOffset=False, weight=1)
        # use Y axis as the aim vector and X axis as the up vector
        self.mainAimConstraint = mc.aimConstraint(self.muscleInsertion, self.muscleBase, aimVector=[0, 1, 0],
                                                  upVector=[1, 0, 0],
                                                  worldUpType='objectrotation', worldUpObject=self.muscleOrigin,
                                                  worldUpVector=[1, 0, 0])

        self.muscleTip = self.createJoint('{0}_muscleTip'.format(self.muscleName), radius=0.5, parent=self.muscleBase)
        mc.pointConstraint(self.muscleInsertion, self.muscleTip, maintainOffset=False, weight=1)

        self.muscleDriver = self.createJoint('{0}_muscleDriver'.format(self.muscleName), radius=0.5,
                                             parent=self.muscleBase)
        self.mainPointConstraint = mc.pointConstraint(self.muscleBase, self.muscleTip, self.muscleDriver,
                                                      maintainOffset=False,
                                                      weight=1)

        mc.parent(self.muscleBase, self.muscleOrigin)
        self.muscleOffset = self.createJoint('{0}_muscleOffset'.format(self.muscleName), radius=0.75,
                                             parent=self.muscleDriver)
        self.muscleJoint = self.createJoint('{0}_JOmuscle'.format(self.muscleName), radius=1.0,
                                            parent=self.muscleOffset)

        self._addSDK()

    def edit(self):
        def createSpaceLocator(scaleValue, **kwargs):
            loc = mc.spaceLocator(**kwargs)[0]
            mc.setAttr(f"{loc}.scale", scaleValue, scaleValue, scaleValue)
            return loc

        mc.setAttr('{0}.overrideEnabled'.format(self.muscleOrigin), 1)
        mc.setAttr('{0}.overrideDisplayType'.format(self.muscleOrigin), 1)
        mc.setAttr('{0}.overrideEnabled'.format(self.muscleInsertion), 1)
        mc.setAttr('{0}.overrideDisplayType'.format(self.muscleInsertion), 1)

        self.originLoc = createSpaceLocator(1, name=f"{self.muscleName}.muscleOrigin_loc")
        mc.matchTransform(self.originLoc, self.muscleOrigin, position=True, rotation=False, scale=False)
        self.insertionLoc = createSpaceLocator(1, name=f"{self.muscleName}.muscleInsertion_loc")
        mc.matchTransform(self.insertionLoc, self.muscleInsertion, position=True, rotation=False, scale=False)

        self.pointConstraintsEdit.extend(mc.pointConstraint(self.originLoc, self.muscleOrigin, maintainOffset=False))
        self.pointConstraintsEdit.extend(
            mc.pointConstraint(self.insertionLoc, self.muscleInsertion, maintainOffset=False))

        mc.aimConstraint(self.insertionLoc, self.originLoc, aimVector=(0, 1, 0), upVector=(1, 0, 0),
                         worldUpType="scene", weight=1)

        mc.aimConstraint(self.originLoc, self.insertionLoc, aimVector=(0, -1, 0), upVector=(1, 0, 0),
                         worldUpType="scene", weight=1)

        driverGrp = mc.group(name=f"{self.muscleName}.muscleCenter_grp", empty=True)
        self.centerLoc = createSpaceLocator(1, name=f"{self.muscleName}.muscleCenter_loc")
        mc.parent(self.centerLoc, driverGrp)
        mc.parent(driverGrp, self.originLoc)

        mc.matchTransform(driverGrp, self.muscleDriver, position=True, rotation=True, scale=False)
        mc.pointConstraint(self.originLoc, self.insertionLoc, driverGrp)
        mc.delete(self.mainPointConstraint)
        self.pointConstraintsEdit.extend(
            mc.pointConstraint(self.centerLoc, self.muscleDriver, maintainOffset=False, weight=1))

    def update(self):
        for ptCon in self.pointConstraintsEdit:
            if mc.objExists(ptCon):
                mc.delete(ptCon)

        self.pointConstraintsEdit = []

        for loc in [self.originLoc, self.insertionLoc, self.centerLoc]:
            if loc and mc.objExists(loc):
                mc.delete(loc)

        self.originLoc = None
        self.insertionLoc = None
        self.centerLoc = None
        mc.setAttr('{0}.overrideEnabled'.format(self.muscleOrigin), 0)
        mc.setAttr('{0}.overrideDisplayType'.format(self.muscleOrigin), 0)
        mc.setAttr('{0}.overrideEnabled'.format(self.muscleInsertion), 0)
        mc.setAttr('{0}.overrideDisplayType'.format(self.muscleInsertion), 0)

        mc.delete(self.mainAimConstraint)

        self.mainPointConstraint = mc.pointConstraint(self.muscleBase, self.muscleTip, self.muscleDriver, mo=True)

        mc.delete(mc.aimConstraint(self.muscleInsertion, self.muscleOrigin, aimVector=(0, 1, 0), upVector=(1, 0, 0),
                                   worldUpType="scene", weight=1))

        self.mainAimConstraint = mc.aimConstraint(self.muscleInsertion, self.muscleBase,
                                                  aimVector=(0, 1, 0),
                                                  upVector=(1, 0, 0),
                                                  worldUpType="objectrotation",
                                                  worldUpObject=self.muscleOrigin,
                                                  worldUpVector=(1, 0, 0))

        animCurveNodes = mc.ls(mc.listConnections(self.muscleJoint, source=True, destination=False), type='animCurve')
        mc.delete(animCurveNodes)

        # reconstruct set driven key data
        self._addSDK()

    def delete(self):
        try:
            self.update()
        except RuntimeError as e:
            print(e)

        if mc.objExists(self.muscleOrigin):
            mc.delete(self.muscleOrigin)

        if mc.objExists(self.muscleInsertion):
            mc.delete(self.muscleInsertion)

    def mirror(self,newMuscleName, originAttachObj, insertionAttachObj):
        originPos = om.MVector(mc.xform(self.muscleOrigin, translation=True, ws=True, query=True))
        insertionPos = om.MVector(mc.xform(self.muscleInsertion, translation=True, ws=True, query=True))
        centerPos = om.MVector(mc.xform(self.muscleDriver, translation=True, ws=True, query=True))

        mirrorOriginPos = om.MVector(-originPos.x, originPos.y, originPos.z)
        mirrorInsertionPos = om.MVector(-insertionPos.x, insertionPos.y, insertionPos.z)
        mirrorCenterPos = om.MVector(-centerPos.x, centerPos.y, centerPos.z)

        muscleLength = om.MVector(insertionPos-originPos).length()
        mirrorMuscleJointGrp = MuscleJointGroup(newMuscleName, muscleLength,
                                                self.compressionFactor, self.stretchFactor,
                                                self.stretchOffset, self.compressionOffset)

        mc.xform(mirrorMuscleJointGrp.originLoc,translation=mirrorOriginPos, worldSpace=True)
        mc.xform(mirrorMuscleJointGrp.insertionLoc,translation=mirrorInsertionPos, worldSpace=True)
        mc.xform(mirrorMuscleJointGrp.centerLoc,translation=mirrorCenterPos, worldSpace=True)

        mc.parent(mirrorMuscleJointGrp.muscleOrigin, originAttachObj)
        mc.parent(mirrorMuscleJointGrp.muscleInsertion, insertionAttachObj)
        mc.parent(mirrorMuscleJointGrp.originLoc, originAttachObj)
        mc.parent(mirrorMuscleJointGrp.insertionLoc, insertionAttachObj)
        return mirrorMuscleJointGrp




    def _addSDK(self):
        """
        Adds driven keyframe relationships to simulate muscle deformation based on the Y-translation
        of the muscle tip joint. This function sets up squash and stretch behavior by keying the
        scale and translation of the muscle joint across all axes (X, Y, Z).
        """
        xzSquashScale = math.sqrt(1.0 / self.compressionFactor)
        xzStretchScale = math.sqrt(1.0 / self.stretchFactor)

        if self.stretchOffset is None:
            stretchOffset = [0.0, 0.0, 0.0]
        else:
            stretchOffset = self.stretchOffset
        if self.compressionOffset is None:
            compressionOffset = [0.0, 0.0, 0.0]
        else:
            compressionOffset = self.compressionOffset

        restLength = mc.getAttr('{0}.translateY'.format(self.muscleTip))

        for index, axis in enumerate('XYZ'):
            # relax length
            mc.setAttr('{0}.scale{1}'.format(self.muscleJoint, axis), 1.0)
            mc.setAttr('{0}.translate{1}'.format(self.muscleJoint, axis), 0.0)
            mc.setDrivenKeyframe('{0}.scale{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip), inTangentType="linear",
                                 outTangentType="linear")
            mc.setDrivenKeyframe('{0}.translate{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip), inTangentType="linear",
                                 outTangentType="linear")

            # stretch length
            mc.setAttr('{0}.translateY'.format(self.muscleTip), restLength * self.stretchFactor)
            if axis == 'Y':
                mc.setAttr('{0}.scale{1}'.format(self.muscleJoint, axis), self.stretchFactor)
            else:
                mc.setAttr('{0}.scale{1}'.format(self.muscleJoint, axis), xzStretchScale)
                mc.setAttr('{0}.translate{1}'.format(self.muscleJoint, axis), stretchOffset[index])

            mc.setDrivenKeyframe('{0}.scale{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip), inTangentType="linear",
                                 outTangentType="linear")
            mc.setDrivenKeyframe('{0}.translate{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip), inTangentType="linear",
                                 outTangentType="linear")
            # compression length
            mc.setAttr('{0}.translateY'.format(self.muscleTip), restLength * self.compressionFactor)
            if axis == 'Y':
                mc.setAttr('{0}.scale{1}'.format(self.muscleJoint, axis), self.compressionFactor)
            else:
                mc.setAttr('{0}.scale{1}'.format(self.muscleJoint, axis), xzSquashScale)
                mc.setAttr('{0}.translate{1}'.format(self.muscleJoint, axis), compressionOffset[index])

            mc.setDrivenKeyframe('{0}.scale{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip),
                                 inTangentType="linear", outTangentType="linear")
            mc.setDrivenKeyframe('{0}.translate{1}'.format(self.muscleJoint, axis),
                                 currentDriver='{0}.translateY'.format(self.muscleTip),
                                 inTangentType="linear", outTangentType="linear")

            mc.setAttr('{0}.translateY'.format(self.muscleTip), restLength)

    @classmethod
    def createFromAttachObjs(cls,
                             muscleName,
                             originAttachObj,
                             insertionAttachObj,
                             compressionFactor=0.5,
                             stretchFactor=1.5,
                             stretchOffset=None,
                             compressionOffset=None):

        originAttachPos = om.MVector(mc.xform(originAttachObj, translation=True, worldSpace=True, query=True))
        insertionAttachPos = om.MVector(mc.xform(insertionAttachObj, translation=True, worldSpace=True, query=True))
        muscleLength = (insertionAttachPos - originAttachPos).length()

        muscleJointGroup = cls(muscleName, muscleLength, compressionFactor, stretchFactor, stretchOffset,
                               compressionOffset)

        # edit mode
        mc.matchTransform(muscleJointGroup.originLoc, originAttachObj)
        mc.matchTransform(muscleJointGroup.insertionLoc, insertionAttachObj)

        mc.parent(muscleJointGroup.muscleOrigin, originAttachObj)
        mc.parent(muscleJointGroup.muscleInsertion, insertionAttachObj)
        mc.parent(muscleJointGroup.originLoc, originAttachObj)
        mc.parent(muscleJointGroup.insertionLoc, insertionAttachObj)

        return muscleJointGroup

    def __str__(self):
        return f"{self.muscleName}"
