#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Eigen/Dense>

class KalmanFilter {
    private:
        // state vector <x_pos, y_pos, x_vel, y_vel, x_acc, y_acc>
        Eigen::Matrix<double, 6, 1> state;

        Eigen::Matrix<double, 6, 6> F; // transition matrix
        Eigen::Matrix<double, 2, 6> H; // GPS measurement matrix

        Eigen::Matrix2d R; // mesurement noise covariance
        Eigen::Matrix<double, 6, 6> Q; // process noise matrix
        double q; // process noise variable

        // estimation uncertainty
        // covariance matrix P tracks uncertainty between all combinations of state variables
        // diagonal is uncertainty in each individual state variable
        Eigen::Matrix<double, 6, 6> P;


    public:
        KalmanFilter(double initial_x_pos, double initial_y_pos, double initial_x_vel, double initial_y_vel, double initial_x_accel, double initial_y_accel, double noise, double process_noise = 0.1) {
            // initialize state and gps matrices
            state << initial_x_pos, initial_y_pos, initial_x_vel, initial_y_vel, initial_x_accel, initial_y_accel;
            H << 1, 0, 0, 0, 0, 0,
                 0, 1, 0, 0, 0, 0;

            // initailize R as GPS has independent noise
            R << noise*noise/3.0, 0,
                 0, noise*noise/3.0;

            q = process_noise;
            
            // inital uncertainty values (can configure later)
            // P << 10, 0, 0, 0,
            //      0, 10, 0, 0,
            //      0, 0, 10, 0,
            //      0, 0, 0, 10;
            P = Eigen::MatrixXd::Identity(6, 6) * 1000.0;
        }

        void predict(double dt) {
            
            // set transition matrix
            F << 1, 0, dt, 0, dt*dt/2, 0,
                 0, 1, 0, dt, 0, dt*dt/2,
                 0, 0, 1, 0, dt, 0,
                 0, 0, 0, 1, 0, dt,
                 0, 0, 0, 0, 1, 0,
                 0, 0, 0, 0, 0, 1;
                 
            // set process noise matrix
            // using discrete white noise acceleration model
            // Q << dt*dt*dt*dt/4, 0, dt*dt*dt/2, 0,
            //      0, dt*dt*dt*dt/4, 0, dt*dt*dt/2,
            //      dt*dt*dt/2, 0, dt*dt, 0,
            //      0, dt*dt*dt/2, 0, dt*dt;
            double dt2 = dt * dt;
            double dt3 = dt2 * dt;
            double dt4 = dt3 * dt;
            double dt5 = dt4 * dt;
            double dt6 = dt5 * dt;

            Q << dt6/36.0, 0,        dt5/12.0, 0,        dt4/6.0, 0,
                 0,        dt6/36.0, 0,        dt5/12.0, 0,       dt4/6.0,
                 dt5/12.0, 0,        dt4/4.0,  0,        dt3/2.0, 0,
                 0,        dt5/12.0, 0,        dt4/4.0,  0,       dt3/2.0,
                 dt4/6.0,  0,        dt3/2.0,  0,        dt2,     0,
                 0,        dt4/6.0,  0,        dt3/2.0,  0,       dt2;

            // multiply by process noise variable (q)
            // assumes same acceleration noise intensity q for x and y
            Q = q*Q;

            // predict postition
            state = F * state;

            // vel is constant (no prediction)
            
            // update covariance matrix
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

            Eigen::Matrix<double, 6, 2> K = P*H.transpose()*S.inverse();


            // update estimates and uncertainty
            // x_new = x_pred + K*y

            state = state + K*y;

            // P_new = (I - K*H)*P_pred but can separate into parts
            P = (Eigen::MatrixXd::Identity(6, 6) - K*H) * P;

        }

        double get_x_pos() const { return state[0]; }

        double get_y_pos() const { return state[1]; }

        double get_x_vel() const { return state[2]; }

        double get_y_vel() const { return state[3]; }

        double get_x_accel() const { return state[4]; }
        
        double get_y_accel() const { return state[5]; }
    };


#endif
