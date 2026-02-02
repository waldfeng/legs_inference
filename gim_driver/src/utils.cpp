/*
created by:   changzhu.feng
created date: 2023.10.8
modified by:  changzhu.feng
modified date:2023.10.18
*/

#include <utils.h>
#include <dlfcn.h>

bool readParameter( string param_file_path, YAML::Node &param_file_yaml )
{
    bool rtn_flag = true;
    ifstream f_ptr(param_file_path.c_str());
    if( f_ptr.good() )
    {
        param_file_yaml = YAML::LoadFile(param_file_path);
    }
    else
    {
        cout<<"error: param file: "<<param_file_path<<" doesn't exit!"<<endl;
        rtn_flag = false;
    }

    return rtn_flag;
}

bool writeParameter( string param_file_path, YAML::Node param_file_yaml )
{   
    bool rtn_flag = true;
    ofstream f_ptr(param_file_path.c_str());
    if( f_ptr.good() )
    {
		f_ptr << param_file_yaml;
    	f_ptr.close();
    }
    else
    {
        cout<<"error: param file: "<<param_file_path<<" doesn't exit!"<<endl;
        rtn_flag = false;
    }
    
    return rtn_flag;
}

string getModuleCurPath( void )
{
   	std::string wdir;
   	Dl_info dl_info;
   	dladdr((void*)getModuleCurPath, &dl_info);
   	
   	std::string path(dl_info.dli_fname);
   	wdir = path.substr(0, path.find_last_of('/') + 1);   	
   	return  wdir;
}

double getClick(struct timeval &timer_last, bool update_click)
{
	struct timeval current_time;
	gettimeofday(&current_time, NULL);
	long spent_time = (current_time.tv_sec * 1000000 + current_time.tv_usec) -
					  (timer_last.tv_sec * 1000000 + timer_last.tv_usec);
	if (update_click)
	{
		timer_last = current_time;
	}
	return double(spent_time) / 1000.0;
}