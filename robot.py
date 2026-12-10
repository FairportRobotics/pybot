import magicbot
import phoenix5
import wpilib

import constants


class MyRobot(magicbot.MagicRobot):
    def createObjects(self):
        """Create motors and stuff here"""
        self.left_leader = phoenix5.WPI_TalonSRX(constants.LEFT_LEADER_ID)
        self.left_follower = phoenix5.WPI_TalonSRX(constants.LEFT_FOLLOWER_ID)
        self.right_leader = phoenix5.WPI_TalonSRX(constants.RIGHT_LEADER_ID)
        self.right_follower = phoenix5.WPI_TalonSRX(constants.RIGHT_FOLLOWER_ID)
        self.left_leader.setInverted(True)
        self.left_follower.setInverted(True)
        # Setup the differential drive
        self.drive = wpilib.drive.DifferentialDrive(self.left_leader, self.right_leader)

    def execute(self):
        self.drive.arcadeDrive(self.speed, self.rotation)
