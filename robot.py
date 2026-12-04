import magicbot
import constants
import phoenix5


class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.left_leader = phoenix5.WPI_TalionSRX(constants.LEFT_LEADER_ID)
        self.left_follow = phoenix5.WPI_TalionSRX(constants.LEFT_FOLLOWER_ID)
        self.right_leader = phoenix5.WPI_TalionSRX(constants.RIGHT_LEADER_ID)
        self.right_follow = phoenix5.WPI_TalionSRX(constants.RIGHT_FOLLOWER_ID)


    def teleopInit(self):
        """Called when teleop starts; optional"""

    def teleopPeriodic(self):
        pass
