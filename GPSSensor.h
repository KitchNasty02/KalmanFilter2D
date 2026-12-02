#pragma once

#include <random>
#include <Eigen/Dense>

using namespace std;

class GPSSensor {
    private:
        double noise;
        random_device rd; // random device for generator
        mt19937 gen; // random generator for noise
        std::uniform_real_distribution<double> x_dist; // probability distribution
        std::uniform_real_distribution<double> y_dist;

    public:
        // could late have different noise for x and y
        GPSSensor(double noise_in) {
            noise = noise_in;

            gen.seed(rd());
            x_dist = uniform_real_distribution<double>(-noise, noise);
            y_dist = uniform_real_distribution<double>(-noise, noise);
        }

        // get actual position with noise to simulate gps data (not exact)
        Eigen::Vector2d measure(double actual_x_pos, double actual_y_pos) {
            Eigen::Vector2d measurements;
            measurements << actual_x_pos + x_dist(gen), 
                            actual_y_pos + y_dist(gen);

            return measurements;
        }
};
