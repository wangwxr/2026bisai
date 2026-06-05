#!/bin/bash

echo "Stopping all ROS nodes and Python processes..."

# 1. Kill ROS nodes cleanly if possible
rosnode kill -a > /dev/null 2>&1

# 2. Wait a bit for nodes to shut down
sleep 2

# 3. Kill any remaining ROS-related processes
ps -ef | grep ros | grep -v grep | awk '{print $2}' | xargs -r kill -9

# 4. Kill all Python processes
ps -ef | grep python | grep -v grep | awk '{print $2}' | xargs -r kill -9

# 5. Clean up ROS logs/master
rosnode cleanup > /dev/null 2>&1

echo "All ROS and Python processes have been terminated."
