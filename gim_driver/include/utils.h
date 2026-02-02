#pragma once

#include <functional>
#include <iostream>
#include <vector>
#include <algorithm>
#include <fstream>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <thread>
#include <memory>
#include <sys/time.h>
#include <cmath>
#include <yaml.h>

using namespace std;

bool readParameter( string param_file_path, YAML::Node &param_file_yaml );

bool writeParameter( string param_file_path, YAML::Node param_file_yaml );

string getModuleCurPath( void );

double getClick(struct timeval &timer_last, bool update_click);

//-------template functions define----------
template<typename T>
void printVec( vector<T> data )
{
    for( auto data_cell:data )
    {
        cout<<dec<<data_cell<<" ";
    }
    cout<<endl;
};

template<typename T>
void printVecVec( vector<vector<T>> data )
{
    for( auto data_cell:data )
    {   
        for( auto data_cell_cell:data_cell )
        {
            cout<<dec<<data_cell_cell<<" ";
        }
        cout<<endl;
    }
};


template<typename T>
void printList( T * data, int len, bool is_hex=false )
{
    for( int i=0; i<len; i++ )
    {   
        if( is_hex )
        {
            cout<<hex<<static_cast<unsigned>(*(data+i))<<" ";
        }
        else
        {
            cout<<*(data+i)<<" ";
        }
    }
    cout<<endl;
};

