#pragma once


class Aircraft {

    private:
        double x_pos;
        double y_pos;
        double x_vel;
        double y_vel;

    public:
        Aircraft(double initial_x_pos, double initial_y_pos, double initial_x_vel, double initial_y_vel) {
            x_pos = initial_x_pos;
            y_pos = initial_y_pos;
            x_vel = initial_x_vel;
            y_vel = initial_y_vel;
        }

        void update(double dt) {
            x_pos += x_vel * dt;
            y_pos += y_vel * dt;
        }

        double get_x_pos() const {
            return x_pos;
        }

        double get_y_pos() const {
            return y_pos;
        }

        double get_x_vel() const {
            return x_vel;
        }

        double get_y_vel() const {
            return y_vel;
        }

};