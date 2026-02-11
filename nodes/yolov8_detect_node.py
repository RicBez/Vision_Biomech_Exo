#!/usr/bin/env python3
"""! @brief Example Python program with Doxygen style comments."""


##
# @mainpage Doxygen Example Project
#
# @section description_main Description
# An example Python program demonstrating how to use Doxygen style comments for
# generating source code documentation with Doxygen.
#
# @section notes_main Notes
# - Add special project notes here that you want to communicate to the user.
#
##

# Imports
import rospy
from std_msgs.msg import Int64
from std_srvs.srv import SetBool

## Documentation for a function.
#
#  More details.
def func():
    pass

class Yolov8Detector:
    """! The Yolov8Detector class.
    Defines the base class for the ROS node
    """
    def __init__(self):
        """! The Yolov8Detector initializer.

        @return  An instance of the Yolov8Detector class initialized with the specified name.
        """
        # Global Constants
        ## Image width
        self.img_width = 0
        ## Image height
        self.img_height = 0
        ## Publisher
        self.pub = rospy.Publisher("/number_count", Int64, queue_size=10)
        ## Subscriber
        self.number_subscriber = rospy.Subscriber("/number", Int64, self.callback_number)

    def callback_number(self, msg):
        """! Method of the callback of the subscriber.
        @param name  message to see [meters]
        @return  An instance of the TempSensor class initialized with the specified name and unit.
        """
        self.counter += msg.data
        new_msg = Int64()
        new_msg.data = self.counter
        self.pub.publish(new_msg)

    def read_video(number, in_min, in_max, out_min, out_max):
        """! Maps a number from one range to another.
        @param number   The input number to map.
        @param in_min   The minimum value of an input number.
        @param in_max   The maximum value of an input number.
        @param out_min  The minimum value of an output number.
        @param out_max  The maximum value of an output number.
        @return  The mapped number.
        """
        ciao=3
        return 8

if __name__ == '__main__':
    rospy.init_node('number_counter')
    Yolov8Detector()
    rospy.spin()

# If you want to generate documentation with doxygen see this:
# https://www.woolseyworkshop.com/2020/06/25/documenting-python-programs-with-doxygen/
# I am respecting the standard