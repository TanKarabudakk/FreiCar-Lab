#include "map_constructor_project/preprocessing.h"
#include <iostream>
#include <fstream>
#include <sstream>
#include <cmath>
#include <stdexcept>
#include <vector>
#include <string>
#include <map>
#include <dirent.h>
#include <sys/types.h>

namespace fs = std::filesystem;
using namespace std;

/*
 * This code was used in the beginning but since it didn't brought us to anything we don't use it anymore,
 * the compute_mean function could actually be used to average different csv files but to do so we need to have
 * a consistent timestamp between files, this could be achieved using use_sim_time set to true in ROS (we discovered it too late)
 */
namespace preprocessing {
    // translate points and save them into an output csv
    void transform_points(const std::string &input_csv, const std::string &output_csv, const double reference) {
        // First, read existing data from output file if it exists
        std::vector <std::vector<std::string>> existing_data;
        std::ifstream outFileRead(output_csv);
        if (outFileRead.is_open()) {
            std::string line;
            // Read header
            std::getline(outFileRead, line);
            std::vector <std::string> header_values;
            std::stringstream header_ss(line);
            std::string header_value;
            while (std::getline(header_ss, header_value, ',')) {
                header_values.push_back(header_value);
            }
            existing_data.push_back(header_values);

            // Read existing data
            while (std::getline(outFileRead, line)) {
                std::vector <std::string> values;
                std::stringstream ss(line);
                std::string value;
                while (std::getline(ss, value, ',')) {
                    values.push_back(value);
                }
                existing_data.push_back(values);
            }
            outFileRead.close();
        }

        // Now read and transform new data from input file
        std::ifstream inFile(input_csv);
        if (!inFile.is_open()) {
            throw std::runtime_error("Error opening input file: " + input_csv);
        }

        // Read header from input file (just to skip it)
        std::string header;
        std::getline(inFile, header);

        // Read and transform new data
        std::string line;
        while (std::getline(inFile, line)) {
            std::vector <std::string> values;
            std::stringstream ss(line);
            std::string value;

            // Split the line into values
            while (std::getline(ss, value, ',')) {
                values.push_back(value);
            }

            // Transform y coordinate (index 2) if it exists
            if (values.size() > 2) {
                try {
                    double y_val = std::stod(values[2]);
                    // Apply the transformation: subtract the reference point
                    double transformed_y = y_val - reference;
                    values[2] = std::to_string(transformed_y);
                } catch (const std::exception &e) {
                    // Handle non-numeric values
                    std::cerr << "Warning: Could not transform y-value in row" << std::endl;
                }
            }
            existing_data.push_back(values);
        }

        inFile.close();

        // Write all data back to output file
        std::ofstream outFile(output_csv);
        if (!outFile.is_open()) {
            throw std::runtime_error("Error opening output file for writing: " + output_csv);
        }

        // Write all data (existing + new)
        for (const auto &row: existing_data) {
            for (size_t i = 0; i < row.size(); ++i) {
                outFile << row[i];
                if (i < row.size() - 1) {
                    outFile << ",";
                }
            }
            outFile << std::endl;
        }

        outFile.close();

        std::cout << "Transformed points appended to: " << output_csv << std::endl;
    }

    // Function to write a 2D vector to a CSV file
    void write_csv(const std::string &filename, const std::vector <std::vector<double>> &data, bool append = false) {
        std::ofstream file;
        if (append) {
            file.open(filename, std::ios_base::app); // Open in append mode
            std::printf("Appending to the csv %zu rows", data.size());
        } else {
            file.open(filename);
        }

        if (!file.is_open()) {
            throw std::runtime_error("Error opening file: " + filename);
        }

        for (const auto &row: data) {
            for (size_t i = 0; i < row.size(); ++i) {
                file << row[i];
                if (i != row.size() - 1) {
                    file << ",";
                }
            }
            file << "\n";
        }
    }


#include <cmath>

    Eigen::Quaterniond calculate_line_orientation(const Eigen::Vector3d &start, const Eigen::Vector3d &end) {
        // Step 1: Calculate the direction of the line (normalized vector)
        Eigen::Vector3d direction = (end - start).normalized();

        // Step 2: Calculate the yaw angle in the XY plane (the angle between the line's direction and the positive X-axis)
        double yaw_angle = std::atan2(direction.y(), direction.x());

        // Step 3: Create a quaternion representing the yaw rotation around the Z-axis
        Eigen::Quaterniond yaw_rotation(
                Eigen::AngleAxisd(-yaw_angle, Eigen::Vector3d::UnitZ())); // Rotate by negative yaw angle

        // Step 4: Return the quaternion representing the rotation to make the yaw 0
        return yaw_rotation;
    }

    std::vector<std::vector<double>> read_csv(const std::string& filename) {
        std::ifstream file(filename);
        std::vector<std::vector<double>> data;
        std::string line;

        while (std::getline(file, line)) {
            std::stringstream ss(line);
            std::string cell;
            std::vector<double> row;

            while (std::getline(ss, cell, ',')) {
                double num;
                std::stringstream(cell) >> num;
                row.push_back(num);
            }

            data.push_back(row);
        }

        return data;
    }
// Function to get a list of all CSV files in the directory
    std::vector<std::string> get_csv_files_in_directory(const std::string &directory) {
        std::vector<std::string> files;
        DIR *dir = opendir(directory.c_str());

        if (dir == nullptr) {
            std::cerr << "Could not open directory: " << directory << std::endl;
            return files;
        }

        struct dirent *entry;
        while ((entry = readdir(dir)) != nullptr) {
            std::string filename = entry->d_name;
            if (filename.find(".csv") != std::string::npos) {
                files.push_back(directory + "/" + filename);
            }
        }

        closedir(dir);
        return files;
    }
// Function to compute the mean for each row and column across all files
    void compute_mean(const std::string &directory, const std::string &output_filepath) {
        // Get all CSV files in the directory
        std::vector<std::string> filepaths = get_csv_files_in_directory(directory);

        // A vector of vectors to store data for each file
        std::vector<std::vector<std::vector<double>>> all_data;

        // Read each CSV file and store its data
        for (const auto &filepath : filepaths) {
            all_data.push_back(read_csv(filepath));
        }

        // Open the output file
        std::ofstream out_file(output_filepath);

        // Write the header (same as input CSV)
        out_file << "t,pos_x,pos_y,pos_z,orient_x,orient_y,orient_z,orient_w" << std::endl;

        // Get the maximum number of rows across all files
        size_t max_rows = 0;
        for (const auto &data : all_data) {
            max_rows = std::max(max_rows, data.size());
        }

        // Iterate through each row index (from 0 to max_rows - 1)
        for (size_t row_idx = 0; row_idx < max_rows; ++row_idx) {
            // Initialize sums for the current row across all files
            std::vector<double> column_sums(8, 0.0);  // 8 columns (t, pos_x, pos_y, pos_z, orient_x, orient_y, orient_z, orient_w)
            size_t count = 0;

            // Compute sum for each column across all files for the current row
            for (const auto &data : all_data) {
                if (row_idx < data.size()) {  // Check if the file has this row
                    for (size_t col = 0; col < 8; ++col) {
                        column_sums[col] += data[row_idx][col];
                    }
                    ++count;  // Increment count for each file that has this row
                }
            }

            // Calculate the mean for each column (avoid division by zero)
            for (size_t col = 0; col < 8; ++col) {
                if (count > 0) {
                    column_sums[col] /= count;
                }
            }

            // Write the mean values to the output file
            for (size_t col = 0; col < 8; ++col) {
                out_file << column_sums[col];
                if (col < 7) out_file << ",";  // Add comma between columns
            }
            out_file << std::endl;
        }

        std::cout << "Means saved to " << output_filepath << std::endl;
    }

}