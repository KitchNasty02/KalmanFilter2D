#pragma once


class Aircraft {

    private:
        double x_pos;
        double y_pos;
        double x_vel;
        double y_vel;
        double x_accel;
        double y_accel;

    public:
        Aircraft(double initial_x_pos, double initial_y_pos, double initial_x_vel, double initial_y_vel, double initial_x_accel, double initial_y_accel) {
            x_pos = initial_x_pos;
            y_pos = initial_y_pos;
            x_vel = initial_x_vel;
            y_vel = initial_y_vel;
            x_accel = initial_x_accel;
            y_accel = initial_y_accel;
        }

        void update(double dt) {
            x_pos += x_vel*dt + x_accel*dt*dt*2;
            y_pos += y_vel*dt + y_accel*dt*dt*2;

            x_vel += x_accel*dt;
            y_vel += y_accel*dt;
        }

        double get_x_pos() const { return x_pos; }

        double get_y_pos() const { return y_pos; }

        double get_x_vel() const { return x_vel; }

        double get_y_vel() const { return y_vel; }

        double get_x_accel() const { return x_accel; }
        
        double get_y_accel() const { return y_accel; }

};