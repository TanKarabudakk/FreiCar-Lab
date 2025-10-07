// preprocessing.hpp
#ifndef PREPROCESSING_HPP
#define PREPROCESSING_HPP

#include <string>
#include <vector>
#include <map>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <filesystem>

/*
 * WE DONT USE THIS CODE
 */
/*
 * Functions to preprocess the csv file
 */
namespace preprocessing {
    /*
     * given an input cvs describing the points of a map we transform them by translating so that the center inner line has the same y as the center point (reference point
     */
    void translate_points(const std::string& input_csv, const std::string& output_csv, const double reference);
    /*
     * rotate the points as to match the orientation of the reference point (0,0,0,1)
     */
    //void rotate_points(const std::string& center_line_csv, const std::string& input_csv, const std::string& output_csv) {
    /*
     *  Given the input csv describing the points of a half loop (e.g. dashed lines left half loop) we make a new half loop that is the projection of that loop
     *  around the center reference point (that is just do _y) and we append it to an already existing output_csv
     */
    void duplicate_and_project_half_loop(const std::string& input_csv, const std::string& output_csv);
    void write_csv(const std::string& filename, const std::vector<std::vector<double>>& data, bool append);
    Eigen::Quaterniond calculate_line_orientation(const Eigen::Vector3d& start, const Eigen::Vector3d& end);
    void rotate_points(const std::string& center_line_csv, const std::string& input_csv, const std::string& output_csv);
    std::vector<std::string> get_csv_files_in_directory(const std::string &directory);
        std::vector<std::vector<double>> read_csv(const std::string& filename);
    void compute_mean(const std::string &directory, const std::string &output_filepath);
    std::map<std::string, double> get_basic_statistics(const std::string& csv_file);
    double distance_from_reference_point(const std::string& csv_file);

}

#endif // PREPROCESSING_HPP