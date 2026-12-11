import magicbot
import phoenix5
import wpilib
import wpilib.drive

import constants


class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.left_leader = phoenix5.WPI_TalonSRX(constants.LEFT_LEADER_ID)
        self.left_follow = phoenix5.WPI_TalonSRX(constants.LEFT_FOLLOWER_ID)
        self.right_leader = phoenix5.WPI_TalonSRX(constants.RIGHT_LEADER_ID)
        self.right_follow = phoenix5.WPI_TalonSRX(constants.RIGHT_FOLLOWER_ID)
        self.robot_drive = wpilib.drive.DifferentialDrive(
            self.left_leader, self.right_leader
        )
        self.right_leader.setInverted(True)
        self.right_follower.setInverted(True)
        self.controller = wpilib.XboxController(constants.DRIVER_CONTROLLER_PORT)

    def teleopInit(self):
        """Called when teleop starts; optional"""

    def teleopPeriodic(self):
        pass
