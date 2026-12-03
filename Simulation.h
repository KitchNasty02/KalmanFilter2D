#include "Aircraft.h"
#include "GPSSensor.h"
#include "KalmanFilter.h"

#include <iostream>
#include <iomanip>
#include <fstream>
#include <Eigen/Dense>

using namespace std;

class Simulation {
    public:
        Simulation(double initial_x_pos, double initial_y_pos, double initial_x_vel, double initial_y_vel, double initial_x_accel, double initial_y_accel, double noise, double dt, int N) {         

            Aircraft plane(initial_x_pos, initial_y_pos, initial_x_vel, initial_y_vel, initial_x_accel, initial_y_accel);
            GPSSensor gps(noise);
            KalmanFilter filter(initial_x_pos, initial_y_pos, initial_x_vel, initial_y_vel, initial_x_accel, initial_y_accel, noise);

            // csv stuff
            ofstream csv_file("simulation_data.csv");

            csv_file << "Time,True_X_Pos,True_Y_Pos,True_X_Vel,True_Y_Vel,GPS_X_Measure,GPS_Y_Measure,Kalman_Est_X_Pos,Kalman_Est_Y_Pos,Kalman_Est_X_Vel,Kalman_Est_Y_Vel\n";
            csv_file << fixed << setprecision(4);

            cout << fixed << setprecision(2);

            for (int i = 0; i < N; i++) {
                
                plane.update(dt); // update sim (actual pos)
                double true_x_pos = plane.get_x_pos();
                double true_y_pos = plane.get_y_pos();
                double true_x_vel = plane.get_x_vel();
                double true_y_vel = plane.get_y_vel();

                Eigen::Vector2d gps_measurement = gps.measure(true_x_pos, true_y_pos); // get gps data
                
                // predict and update (correction) kalman filter
                filter.predict(dt);
                filter.update(gps_measurement);

                double est_x_pos = filter.get_x_pos();
                double est_y_pos = filter.get_y_pos();
                double est_x_vel = filter.get_x_vel();
                double est_y_vel = filter.get_y_vel();
                
                // print to console
                cout << "Time: " << (i + 1) * dt
                    << " | GPS X Measure: " << gps_measurement[0]
                    << " | GPS Y Measure: " << gps_measurement[1]
                    << " | True X Pos: " << true_x_pos
                    << " | True Y Pos: " << true_y_pos
                    << " | Estimated X Pos: " << est_x_pos
                    << " | Estimated Y Pos: " << est_y_pos
                    << endl;
                
                // write to csv
                csv_file << (i + 1) * dt << ","
                         << true_x_pos << ","
                         << true_y_pos << ","
                         << true_x_vel << ","
                         << true_y_vel << ","
                         << gps_measurement[0] << ","
                         << gps_measurement[1] << ","
                         << est_x_pos << ","
                         << est_y_pos << ","
                         << est_x_vel << ","
                         << est_y_vel << "\n";
            }

            csv_file.close();
            cout << "Data successfully exported to simulation_data.csv\n";

        }
};

