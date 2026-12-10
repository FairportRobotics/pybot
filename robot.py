import magicbot
import phoenix5

import constants


class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.Left_leader = phoenix5.WPI_TalonSRX(constants.LEFT_LEADER_ID)
        self.Left_follower = phoenix5.WPI_TalonSRX(constants.LEFT_FOLLOWER_ID)
        self.Right_leader = phoenix5.WPI_TalonSRX(constants.RIGHT_LEADER_ID)
        self.Right_follower = phoenix5.WPI_TalonSRX(constants.RIGHT_FOLLOWER_ID)

    def teleopInit(self):
        """Called when teleop starts; optional"""

    def teleopPeriodic(self):
        pass
