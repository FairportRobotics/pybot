import magicbot
import phoenix5

import constants


class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.left_leader = phoenix5.WPI_TalonSRX(constants.LEFT_LEADER_ID)
        self.left_follower = phoenix5.WPI_TalonSRX(constants.LEFT_FOLLOWER_ID)
        self.right_leader = phoenix5.WPI_TalonSRX(constants.RIGHT_LEADER_ID)
        self.right_follower = phoenix5.WPI_TalonSRX(constants.RIGHT_FOLLOWER_ID)

    def teleopInit(self):
        """Called when teleop starts; optional"""

    def teleopPeriodic(self):
        pass
