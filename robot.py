import magicbot
import constants
import phoenix5
import wpilib
import wpilib.drive

class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.left_leader = phoenix5.WPI_TalonSRX(constants.LEFT_LEADER_ID)
        self.left_follow = phoenix5.WPI_TalonSRX(constants.LEFT_FOLLOWER_ID)
        self.right_leader = phoenix5.WPI_TalonSRX(constants.RIGHT_LEADER_ID)
        self.right_follow = phoenix5.WPI_TalonSRX(constants.RIGHT_FOLLOWER_ID)
        self.robot_drive = wpilib.drive.DifferentialDrive(self.left_leader, self.right_leader)
        self.right_leader.set_inverted(True)

self.right_follower.set_inverted



def teleopInit(self):
        """Called when teleop starts; optional"""

def teleopPeriodic(self):
        pass

        self.right_leader = wpilib.TalonSRX(1)
        self.robot_drive = wpilib.drive.DifferentialDrive(
            self.left_leader, self.right_leader
        )
        self.controller = wpilib.XboxController(0)
        self.timer = wpilib.Timer()

        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
 