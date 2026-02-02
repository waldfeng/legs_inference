/*
created by:   changzhu.feng
created date: 2023.4.25
modified by:  changzhu.feng
modified date:2023.4.25
*/

#include <plan.h>

CPLAN::CPLAN( vector<int> ids_,  vector<float> max_pos_vec_, vector<float> min_pos_vec_, vector<float> max_vel_vec_, vector<float> max_acc_vec_ )
{
    joints_num = ids_.size();
    ids = ids_;
    for( int i=0; i<joints_num; i++ )
    {
        max_vel_vec.push_back( max_vel_vec_[i] );
        max_acc_vec.push_back( max_acc_vec_[i] );
        max_pos_vec.push_back( max_pos_vec_[i] );
        min_pos_vec.push_back( min_pos_vec_[i] );
    }
}

bool CPLAN::jointPlan( int joint_id,  vector<float> &planned_pos, float s_pos, float s_vel, float e_pos, float e_vel, float time_interval, float time, bool pos_limit_enable  )
{   
    auto iter_find_id = find(ids.begin(), ids.end(), joint_id );
    if( iter_find_id == ids.end() )
    {
        cout<<"Error: can't find joint_id: "<<joint_id<<endl;
        return false;
    }

    bool rtn_flag;
    int joint_index = std::distance(ids.begin(), iter_find_id);
    // pos_limit
    if( pos_limit_enable )
    {
        if( e_pos > max_pos_vec[joint_index] )
        {
            e_pos = max_pos_vec[joint_index];
        }
        else if( e_pos < min_pos_vec[joint_index] )
        {
            e_pos = min_pos_vec[joint_index];
        }
    }
    double need_time = jointPlanNeedMoreTime( joint_index, s_pos, s_vel, e_pos, e_vel );
    if( need_time > time )
    {
        cout<<"joint ["<<joint_id<<"] plan need more time ["<<need_time<<"] than ["<<time<<"]"<<endl;
        time = need_time;
    }
    rtn_flag =  jointPlanCaculation( joint_index, planned_pos, s_pos, s_vel, e_pos, e_vel, time_interval, time);
    return rtn_flag;
}

bool CPLAN::jointsPlan( vector<int> ids_list, vector<vector<float>> &planned_pos, vector<float> s_pos, vector<float> s_vel, vector<float> e_pos, vector<float> e_vel, float time_interval, float time, bool pos_limit_enable )
{   
    bool rtn_flag;
    int joints_num = ids_list.size();
    vector<double> max_vel, max_acc;
    vector<int> joints_index;
    for( int i=0; i<joints_num; i++ )
    {   
        auto iter_find_id = find(ids.begin(), ids.end(), ids_list[i] );
        if( iter_find_id == ids.end() )
        {
            cout<<"Error: can't find joint_id: "<<ids_list[i]<<endl;
            return false;
        }
        int  joint_index = std::distance(ids.begin(), iter_find_id);
        // pos_limit
        if( pos_limit_enable )
        {
            if( e_pos[i] > max_pos_vec[joint_index] )
            {
                e_pos[i] = max_pos_vec[joint_index];
            }
            else if( e_pos[i] < min_pos_vec[joint_index] )
            {
                e_pos[i] = min_pos_vec[joint_index];
            }
        }
        joints_index.push_back( joint_index );
        max_vel.push_back( max_vel_vec[ joint_index ] );
        max_acc.push_back( max_acc_vec[ joint_index ] );
        double need_time = jointPlanNeedMoreTime( joint_index, s_pos[i], s_vel[i], e_pos[i], e_vel[i] );
        if( need_time > time )
        {
            cout<<"joint ["<<ids_list[i]<<"] need more time ["<<need_time<<"] than time ["<<time<<"]"<<endl;
            time=need_time;
        }
    }

    vector<vector<float>> planned_pos_temp;
    for( int i=0; i<joints_num; i++ )
    {   
        vector<float> planned_pos_one_joint;
        rtn_flag =  jointPlanCaculation( joints_index[i], planned_pos_one_joint, s_pos[i], s_vel[i], e_pos[i], e_vel[i], time_interval, time );
        if( !rtn_flag )
        {   
            planned_pos.clear();
            return rtn_flag;
        }
        planned_pos_temp.push_back( planned_pos_one_joint );
    }
    
    // write to planned_pos
    planned_pos.clear();
    int planned_size = 0;
    if( planned_pos_temp.size() > 0 )
    {
        planned_size = planned_pos_temp[0].size();
        for( int i=0; i<planned_size; i++ )
        {
            vector<float> planned_pos_one_frame;
            for( int j=0; j<joints_num; j++ ) planned_pos_one_frame.push_back( planned_pos_temp[j][i] );
            planned_pos.push_back( planned_pos_one_frame );
        }
    }
    
    return rtn_flag;
}

bool CPLAN::jointsPlan( vector<int> ids_list, vector<vector<float>> &planned_pos, vector<float> s_pos, vector<float> e_pos, float time_interval, float time, bool pos_limit_enable )
{
    bool rtn_flag = true;
    int joints_num = ids_list.size();
    vector<float> s_vel(joints_num, 0);
    vector<float> e_vel(joints_num, 0);

    rtn_flag = jointsPlan( ids_list, planned_pos, s_pos, s_vel, e_pos, e_vel, time_interval, time, pos_limit_enable);

    return rtn_flag;
}

//-------------------private functions define------------------------------ 
double CPLAN::planNeedMoreTime( double s, double s_vel, double e_vel, double max_vel, double max_acc )
{
    // caculate min time
    if( abs(s_vel) > max_vel || abs(e_vel) > max_vel )
    {
        cout<<"plan stage caculation Error: s_vel ["<<s_vel<<"] or e_vel ["<<e_vel<<"] more than max_vel: ["<<max_vel<<"]"<<endl;
        return false;
    }
    if( s < 0 )
    {
        max_vel = -max_vel; max_acc = -max_acc;
    }
    //caculate min time needed 
    double tn_tmp = max_acc*s + 0.5*e_vel*e_vel + 0.5*s_vel*s_vel;
    double tn1_1 = (max_acc*(-e_vel/max_acc - pow(tn_tmp,0.5)/max_acc) + e_vel - s_vel)/max_acc;
    double tn1_2 = (max_acc*(-e_vel/max_acc + pow(tn_tmp,0.5)/max_acc) + e_vel - s_vel)/max_acc;
    double tn2_1 = -e_vel/max_acc - pow(tn_tmp,0.5)/max_acc;
    double tn2_2 = -e_vel/max_acc + pow(tn_tmp,0.5)/max_acc;
    double tn1, tn2, t_mid=0;
    if( tn1_1 >=0 && tn2_1 >=0 )
    { tn1 = tn1_1; tn2 = tn2_1;}
    else if ( tn1_2 >=0 && tn2_2 >=0 )
    { tn1 = tn1_2; tn2 = tn2_2;}
    else
    {
        cout<<"Error: caculate min_time needed,"<<"s:"<<s<<"s_vel:"<<s_vel<<"e_vel:"<<e_vel<<"max_vel:"<<max_vel<<"max_acc:"<<max_acc<<endl;
        return false;
    }
    
    //caculate time if cut_off_vel == max_vel
    double s_upto_max_vel_time = (max_vel - s_vel)/max_acc;
    double e_upto_max_vel_time = (max_vel - e_vel)/max_acc;
    if( s_upto_max_vel_time < tn1 )
    {
        double c_t1 = (max_vel-s_vel)/max_acc;
        double c_t2 = (max_vel-e_vel)/max_acc;
        double cut_off_dis = (tn1+tn2-c_t1-c_t2) * (tn1+tn2-c_t1-c_t2) * max_acc / 4.0;
        double c_mid = tn1+tn2-c_t1-c_t2 + cut_off_dis/max_vel;
        if( c_t1 >=0 && c_t2>=0 && c_mid>=0 )
        {
            tn1 = c_t1; tn2=c_t2; t_mid = c_mid;
        }
        else
        {
            cout<<"Error: if cut_off_vel is max_vel, t1 ["<<c_t1<<"] t2 ["<<c_t2<<"] t_mid ["<<c_mid<<"]"<<endl;
        }
    }

    // cout<<"s_vel:"<<s_vel<<"e_vel:"<<e_vel<<"max_acc:"<<max_acc<<"max_vel:"<<max_vel<<endl;
    // cout<<"need_time:"<<(tn1+tn2+t_mid)<<"tn1:"<<tn1<<"tn2:"<<tn2<<"t_mid:"<<t_mid<<endl;

    return 1.01*(tn1+tn2+t_mid);
}

bool CPLAN::planStageCaculation( double &t1, double &t2, double &t3, double s, double s_vel, double e_vel, double max_vel, double max_acc, double time )
{
    // caculate t1,t2,t3
    double t_tmp = 0.25*max_acc*max_acc*time*time - max_acc*s + 0.5*max_acc*time*e_vel + 0.5*max_acc*time*s_vel - 0.25*e_vel*e_vel + 0.5*e_vel*s_vel - 0.25*s_vel*s_vel;
    if( t_tmp < 0 )
    {
        cout<<"joint plan error, t_tmp:"<<t_tmp<<endl; return false;
    }
    double t1_1 = 0.5*(max_acc*time + e_vel - s_vel - 2.0*pow(t_tmp, 0.5))/max_acc;
    double t1_2 = 0.5*(max_acc*time + e_vel - s_vel + 2.0*pow(t_tmp, 0.5))/max_acc;
    
    double t2_1 =  2.0*pow(t_tmp,0.5)/max_acc;
    double t2_2 = -2.0*pow(t_tmp,0.5)/max_acc;
    
    double t3_1 = 0.5*(max_acc*time - e_vel + s_vel)/max_acc - pow(t_tmp,0.5)/max_acc;
    double t3_2 = 0.5*(max_acc*time - e_vel + s_vel)/max_acc + pow(t_tmp,0.5)/max_acc;

    // cout<<"t1_1:"<<t1_1<<" t2_1:"<<t2_1<<" t3_1:"<<t3_1<<endl;
    // cout<<"t1_2:"<<t1_2<<" t2_2:"<<t2_2<<" t3_2:"<<t3_2<<endl;
    
    if( t1_1 >=0 && t2_1 >=0 && t3_1 >=0 )
    {
        t1 = t1_1;t2 = t2_1;t3 = t3_1;
    }
    else if(  t1_2 >=0 && t2_2 >=0 && t3_2 >=0 )
    {
        t1 = t1_2;t2 = t2_2;t3 = t3_2;
    }
    else
    {
        cout<<"joint plan error, s_vel:"<<s_vel<<" e_vel:"<<e_vel<<endl; return false;
    }

    return true;
}

vector<float> CPLAN::genPosWithTimeInterval( double t1, double t2, double t3,  double s_pos, double s_vel, double max_acc, double time_interval )
{
    vector<float> planned_pos;
    double p1 = s_vel*t1 + 0.5*max_acc*t1*t1;
    double s1_end_vel = s_vel + max_acc*t1;
    double p2 = s1_end_vel*t2;
    double p3 = s1_end_vel*t3 - 0.5*max_acc*t3*t3;
    double pos_temp = 0;
    
    double time = 0;
    planned_pos.push_back(s_pos);
    while( true )
    {   
        time += time_interval;
        if( time <= t1 )
        {   
            pos_temp = s_pos + s_vel*time + 0.5*max_acc*time*time;
        }
        else if( time <= (t1+t2) )
        {
            pos_temp = s_pos + p1 + s1_end_vel*( time - t1 );
        }
        else if( time <= (t1+t2+t3) )
        {   
            pos_temp = s_pos + p1 + p2 + s1_end_vel*( time - t1 - t2 ) - 0.5*max_acc*( time - t1 - t2 )*( time - t1 - t2 );
        }
        
        if(abs(time - (t1+t2+t3)) < 1e-8 || time > (t1+t2+t3))
        {
            planned_pos.push_back( s_pos + p1 + p2 + p3 );
            break;
        }
        else
        {
            planned_pos.push_back( pos_temp );
        }
    }

    return planned_pos;
}

double CPLAN::jointPlanNeedMoreTime( int joint_index, double s_pos, double s_vel, double e_pos, double e_vel )
{   
    return planNeedMoreTime( e_pos - s_pos, s_vel, e_vel, max_vel_vec[ joint_index ], max_acc_vec[ joint_index ] );
}

bool CPLAN::jointPlanCaculation( int joint_index,  vector<float> &planned_pos, double s_pos, double s_vel, double e_pos, double e_vel, double time_interval, double time )
{   
    bool rtn_flag;
    
    double max_vel = max_vel_vec[ joint_index ];
    double max_acc = max_acc_vec[ joint_index ];
    double s=e_pos - s_pos;
    if( s < 0 )
    {
        max_vel = -max_vel; max_acc = -max_acc;
    }
    
    double t1,t2,t3;
    rtn_flag = planStageCaculation( t1, t2, t3, s, s_vel, e_vel, max_vel, max_acc, time );
    if( !rtn_flag ) return rtn_flag;

    planned_pos = genPosWithTimeInterval( t1, t2, t3,  s_pos, s_vel, max_acc, time_interval );

    // cout<<"planned_pos_vel ["<<dec<<planned_pos_vel.size()<<"]"<<endl;
    return true;
}