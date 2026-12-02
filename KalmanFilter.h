#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Eigen/Dense>

class KalmanFilter {
    private:
        // state vector <x_pos_est, y_pos_est, x_vel_est, y_vel_est>
        Eigen::Vector4d state;

        Eigen::Matrix4d F; // transition matrix
        Eigen::Matrix<double, 2, 4> H; // GPS measurement matrix

        Eigen::Matrix2d R; // mesurement noise covariance
        Eigen::Matrix4d Q; // process noise matrix
        double q; // process noise variable

        // estimation uncertainty
        // covariance matrix P tracks uncertainty between all combinations of state variables
        // diagonal is uncertainty in each individual state variable
        Eigen::Matrix4d P;


    public:
        KalmanFilter(double initial_x_pos, double initial_y_pos, double initial_x_vel, double initial_y_vel, double noise, double process_noise = 0.1) {
            // initialize state and gps matrices
            state << initial_x_pos, initial_y_pos, initial_x_vel, initial_y_vel;
            H << 1, 0, 0, 0,
                 0, 1, 0, 0;

            // initailize R as GPS has independent noise
            R << noise*noise/3.0, 0,
                 0, noise*noise/3.0;

            q = process_noise;
            
            // inital uncertainty values (can configure later)
            P << 10, 0, 0, 0,
                 0, 10, 0, 0,
                 0, 0, 10, 0,
                 0, 0, 0, 10;
        }

        void predict(double dt) {
            
            // set transition matrix
            F << 1, 0, dt, 0,
                 0, 1, 0, dt,
                 0, 0, 1, 0,
                 0, 0, 0, 1;

            // set process noise matrix
            Q << dt*dt*dt*dt/4, 0, dt*dt*dt/2, 0,
                 0, dt*dt*dt*dt/4, 0, dt*dt*dt/2,
                 dt*dt*dt/2, 0, dt*dt, 0,
                 0, dt*dt*dt/2, 0, dt*dt;

            // multiply by process noise variable (q)
            // assumes same acceleration noise intensity q for x and y
            Q = q*Q;

            // predict postition
            state = F * state;

            // vel is constant (no prediction)

            // P_pred = FPF^T + Q
            P = F*P*F.transpose() + Q;
        
        }

        void update(Eigen::Vector2d measurement) {

            /* residual (or innovation): difference between what sensor says and what filter expected
                y = z - H*x_pred

                z = GPS measurement
            */
            
            // measurement is 2d vector <x_GPS, y_GPS>
            Eigen::Vector2d y = measurement - H * state;

            /*  innovation covariance (S): total uncertainty of the measurment combined with prediction uncertainty
                S = H*P_pred*H^T + R 
            */

            Eigen::Matrix2d S = H*P*H.transpose() + R;

            /* Kalman filter gain: vector determining how much weight to give model vs sensor
                first element controls position correction and second controls velocity correction
                
                K = P*H^T*S^-1

                4x2 matrix
            */

            Eigen::Matrix<double, 4, 2> K = P*H.transpose()*S.inverse();


            // update estimates and uncertainty
            // x_new = x_pred + K*y

            state = state + K*y;

            // P_new = (I - K*H)*P_pred but can separate into parts
            P = (Eigen::Matrix4d::Identity() - K*H) * P;

        }

        double get_x_pos() const {
            return state[0];
        }

        double get_y_pos() const {
            return state[1];
        }

        double get_x_vel() const {
            return state[2];
        }

        double get_y_vel() const {
            return state[3];
        }
};


#endif
