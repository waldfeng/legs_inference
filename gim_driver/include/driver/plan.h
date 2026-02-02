#pragma once

#include <utils.h>

class CPLAN{
    public:
        CPLAN( vector<int> ids,  vector<float> max_pos_vec, vector<float> min_pos_vec, vector<float> max_vel_vec, vector<float> max_acc_vec );
        
        ~CPLAN( void ) {};

        bool jointPlan( int joint_id,  vector<float> &planned_pos, float s_pos, float s_vel, float e_pos, float e_vel, float time_interval, float time, bool pos_limit_enable = true  );

        bool jointsPlan( vector<int> ids_list, vector<vector<float>> &planned_pos, vector<float> s_pos, vector<float> s_vel, vector<float> e_pos, vector<float> e_vel, float time_interval, float time, bool pos_limit_enable = true );

        bool jointsPlan( vector<int> ids_list, vector<vector<float>> &planned_pos, vector<float> s_pos, vector<float> e_pos, float time_interval, float time, bool pos_limit_enable = true );

    private:
        int joints_num;

        vector<int> ids;
        
        vector<double> max_pos_vec;
        
        vector<double> min_pos_vec;
        
        vector<double> max_vel_vec;
        
        vector<double> max_acc_vec;
        
        double planNeedMoreTime( double s, double s_vel, double e_vel, double max_vel, double max_acc );

        bool planStageCaculation( double &t1, double &t2, double &t3, double s, double s_vel, double e_vel, double max_vel, double max_acc, double time );

        vector<float> genPosWithTimeInterval( double t1, double t2, double t3,  double s_pos, double s_vel, double max_acc, double time_interval );

        double jointPlanNeedMoreTime( int joint_index, double s_pos, double s_vel, double e_pos, double e_vel );

        bool jointPlanCaculation( int joint_index,  vector<float> &planned_pos, double s_pos, double s_vel, double e_pos, double e_vel, double time_interval, double time );

};