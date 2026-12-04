import magicbot
import constants
import pheonix5

class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.Left_leader = pheonix5.WPI_TalonFX(constants.LEFT_LEADER_ID)
        self.Left_follower = pheonix5.WPI_TalonFX(constants.LEFT_FOLLOWER_ID)
        self.Right_leader = pheonix5.WPI_TalonFX(constants.RIGHT_LEADER_ID)
        self.Right_follower = pheonix5.WPI_TalonFX(constants.RIGHT_FOLLOWER_ID)

    def teleopInit(self):
        """Called when teleop starts; optional"""

    def teleopPeriodic(self):
        pass
