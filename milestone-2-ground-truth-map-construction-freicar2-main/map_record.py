import os
import csv
import rosbag
import sys
import pandas as pd
import matplotlib.pyplot as plt

def rosbag_to_csv(rostopic_name):

    ##################
    # DESCRIPTION:
    # Creates CSV files of the map from a rosbag (for visualization with e.g. pybullet)
    #

    filename = sys.argv[2]
    directory = sys.argv[1]
    print("Reading the rosbag file")
    if not directory.endswith("/"):
        directory += "/"
    extension = ""
    if not filename.endswith(".bag"):
        extension = ".bag"
    bag = rosbag.Bag(directory + filename + extension)

    # Create directory with name filename (without extension)
    results_dir = directory + filename[:-4] + "_results"
    if not os.path.exists(results_dir):
        os.makedirs(results_dir)

    print("Writing map data to CSV")

    with open(results_dir +"/"+filename+'_map_data.csv', mode='w') as data_file:
        data_writer = csv.writer(data_file, delimiter=',', quotechar='"', quoting=csv.QUOTE_MINIMAL)
        data_writer.writerow(['t', 'pos_x', 'pos_y', 'pos_z',
                              'orient_x', 'orient_y', 'orient_z', 'orient_w'])
        # Get all message on the /joint states topic
        for topic, msg, t in bag.read_messages(topics=[rostopic_name]):
            print(topic)
            pose = msg.pose.pose
            position = pose.position
            orientation = pose.orientation
            print("Position: {}".format(position))
            data_writer.writerow([t, position.x, position.y, position.z, orientation.x, orientation.y, orientation.z, orientation.w])

    print("Finished creating csv file!")
    bag.close()


def plot_path():

    # Load the CSV file
    data = pd.read_csv(os.getcwd() + '/bag_files/2024-11-07-09-30-53_results/2024-11-07-09-30-53.bag_map_data.csv')

    # Extract the pos_x and pos_y columns
    x = data['pos_x']
    y = data['pos_y']

    # Plot the points
    plt.scatter(x, y, color='blue', marker='o', label='Positions')
    plt.xlabel('pos_x')
    plt.ylabel('pos_y')
    plt.title('Scatter Plot of Positions')
    plt.legend()
    plt.grid(True)
    plt.savefig(os.getcwd() + 'path.png')
    plt.show()

if __name__ == '__main__':
    """
    for topic, msg, t in bag.read_messages(topics=['/mapping_tool/odometry/']):
        print(msg)
    bag.close()
    """
    rostopic_name = '/mapping_tool/odometry/'
    rosbag_to_csv(rostopic_name)
    plot_path()
