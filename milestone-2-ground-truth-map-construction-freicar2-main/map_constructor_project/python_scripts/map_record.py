import os
import csv
import rosbag
import sys
import pandas as pd
import matplotlib.pyplot as plt

import os
import rosbag
import csv
import sys
# if inverte_yaw  = True save the rosbag files into a csv with quaternion representing the negated yaw
def rosbag_to_csv(rostopic_name, save_path, inverted_yaw=False):
    ##################
    # DESCRIPTION:
    # Creates CSV files of the map from multiple rosbag files in a directory and applies smoothing filter
    #

    directory = sys.argv[1]  # directory where .bag files are stored
    print("Reading the rosbag files in the directory:", directory)

    if not directory.endswith("/"):
        directory += "/"

    # Get all the .bag files in the directory
    bag_files = [f for f in os.listdir(directory) if f.endswith('.bag')]

    if not bag_files:
        print("No .bag files found in the specified directory.")
        return

    print(f"Found {len(bag_files)} .bag files.")

    for filename in bag_files:
        print(f"Processing {filename}")
        bag = rosbag.Bag(directory + filename)
        # Define the path for saving CSV
        csv_filename = os.path.join(save_path, filename.replace('.bag', '.csv'))
        print(f"Writing map data to CSV: {csv_filename}")

        # Open the CSV file for writing
        with open(csv_filename, mode='w') as data_file:
            data_writer = csv.writer(data_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)
            data_writer.writerow(['t', 'pos_x', 'pos_y', 'pos_z', 'orient_x', 'orient_y', 'orient_z', 'orient_w'])

            # Get all messages on the specified rostopic
            for topic, msg, t in bag.read_messages(topics=[rostopic_name, "/" + rostopic_name]):
                pose = msg.pose.pose
                position = pose.position
                orientation = pose.orientation
                data_writer.writerow([t, position.x, position.y, position.z,
                                      orientation.x, orientation.y, orientation.z, orientation.w])
        print(f"Finished creating CSV file for {filename}")
        smooth_path(csv_filename, csv_filename)
        keep_yaw_only(csv_filename, csv_filename)
        if inverted_yaw:
            invert_yaw(csv_filename, csv_filename)
        bag.close()

    print("Finished processing all .bag files!")

from scipy.spatial.transform import Rotation as R

# invert the yaw angle and saves it in a new csv in quaternion
def invert_yaw(input_csv, output_csv):
    """
    Reads quaternions from CSV, inverts the yaw angle, and saves back to CSV.
    """
    import pandas as pd
    import numpy as np
    from scipy.spatial.transform import Rotation

    df = pd.read_csv(input_csv)

    for i in range(len(df)):
        # Extract quaternion
        quat = [df.loc[i, 'orient_x'],
                df.loc[i, 'orient_y'],
                df.loc[i, 'orient_z'],
                df.loc[i, 'orient_w']]

        # Convert to euler
        rot = Rotation.from_quat(quat)
        euler = rot.as_euler('xyz', degrees=False)

        # Invert yaw (add pi to flip 180 degrees)
        euler[2] = euler[2] + np.pi if euler[2] < 0 else euler[2] - np.pi

        # Convert back to quaternion
        new_rot = Rotation.from_euler('xyz', euler, degrees=False)
        new_quat = new_rot.as_quat()

        # Update DataFrame
        df.loc[i, 'orient_x'] = new_quat[0]
        df.loc[i, 'orient_y'] = new_quat[1]
        df.loc[i, 'orient_z'] = new_quat[2]
        df.loc[i, 'orient_w'] = new_quat[3]

    df.to_csv(output_csv, index=False)





def keep_yaw_only(input_csv, output_csv):
    """
    Reads quaternions from CSV, zeros out pitch and roll while preserving yaw,
    and saves the modified orientations back to CSV.
    """
    import pandas as pd
    import numpy as np
    from scipy.spatial.transform import Rotation

    # Read CSV
    df = pd.read_csv(input_csv)

    # Process each row
    for i in range(len(df)):
        # Get quaternion
        quat = [df.loc[i, 'orient_x'],
                df.loc[i, 'orient_y'],
                df.loc[i, 'orient_z'],
                df.loc[i, 'orient_w']]

        # Convert to euler angles
        rot = Rotation.from_quat(quat)
        euler = rot.as_euler('xyz', degrees=False)

        # Keep only yaw (rotation around z-axis)
        euler[0] = 0  # roll
        euler[1] = 0  # pitch
        # euler[2] remains unchanged (yaw)

        # Convert back to quaternion
        new_rot = Rotation.from_euler('xyz', euler, degrees=False)
        new_quat = new_rot.as_quat()

        # Update DataFrame
        df.loc[i, 'orient_x'] = new_quat[0]
        df.loc[i, 'orient_y'] = new_quat[1]
        df.loc[i, 'orient_z'] = new_quat[2]
        df.loc[i, 'orient_w'] = new_quat[3]

    # Save modified data
    df.to_csv(output_csv, index=False)



import pandas as pd
import numpy as np
from scipy.spatial.transform import Rotation as R

# in our project we just smooth the path applying a moving average filter for the positions andf a SLERP for the orientations
def smooth_positions(df, window=5):
    # Apply moving average filter to positions
    for axis in ['pos_x', 'pos_y', 'pos_z']:
        df[axis] = df[axis].rolling(window=window, min_periods=1, center=True).mean()

    return df



def slerp(q1, q2, t):
    # Perform spherical linear interpolation (SLERP) between two quaternions
    r1 = R.from_quat(q1)
    r2 = R.from_quat(q2)
    return R.slerp(t, r1, r2).as_quat()

def smooth_orientations(df, window=5):
    # Smooth orientations using SLERP
    quaternions = df[['orient_x', 'orient_y', 'orient_z', 'orient_w']].to_numpy()
    smoothed_quaternions = []

    for i in range(len(quaternions)):
        if i < window // 2 or i >= len(quaternions) - window // 2:
            # Keep the original quaternion for the edges
            smoothed_quaternions.append(quaternions[i])
        else:
            # Average window size of quaternions
            q_window = quaternions[i - window // 2 : i + window // 2 + 1]
            avg_quaternion = np.mean(q_window, axis=0)  # Average in quaternion space
            avg_quaternion /= np.linalg.norm(avg_quaternion)  # Normalize
            smoothed_quaternions.append(avg_quaternion)

    smoothed_quaternions = np.array(smoothed_quaternions)
    df['orient_x'], df['orient_y'], df['orient_z'], df['orient_w'] = smoothed_quaternions.T
    return df

def smooth_path(csv_path, output_path, window=5):
    # Read the CSV file
    df = pd.read_csv(csv_path)

    # Smooth positions and orientations
    df = smooth_positions(df, window=window)
    df = smooth_orientations(df, window=window)

    # Save the smoothed path back to CSV
    df.to_csv(output_path, index=False)
    print(f"Smoothed path saved to {output_path}")
# argv[1] = full path to directory where the bag files are
# argv[2] = name of directory to save csv files for each bag file
if __name__ == '__main__':
    csv_path = '/csv_files/'
    save_path = os.path.join('/home/freicar/freicar_ws/src/milestone-2-ground-truth-map-construction-freicar2/map_constructor_project/csv_files',  sys.argv[2])
    rostopic_name = 'mapping_tool/odometry/'
    rosbag_to_csv(rostopic_name, save_path, inverted_yaw=True)
    #plot_points(save_path)
