**How to run the code:**
1) run the python script to read from all the bag files from a directory and convert them to csv files after applying a smoothing filter
`   python map_record.py /home/freicar/bag_files/stopping_lines/ filtered_stopping_lines
`   where the first is the full filepath of the bag files and the latter is the name of the directory where to save the csv files. The csv files in this case will be saved inside the path csv_files/filter_stopping_lines
   in the main the files are read into 4 directories so zou should save the data according to these names: filter_continuous_lines, filter_dashed_lines, filter_stopping_lines and additional_lines_for_segmentation.
   The additional lines for segmentation are continuous lines one could add to have a better segmentation of the map.
3) run in terminal `rosrun map_constructor_project map_constructor /home/freicar/freicar_ws/src/milestone-2-ground-truth-map-construction-freicar2/map_constructor_project/csv_files`
   where the argument is the full filepath where the csv files are stored
4) to visualize the results open rviz set the frame to map and show topics `pointcloud_topic`, `pointcloud_segmentation_topic` and `occupancy_grid`
5) Other then this a file named `binary_road_map.jpg` and `segmented_road_map.jpg` will be saved in the currentz working directory showing the segmentation of the map.

