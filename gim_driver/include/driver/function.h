/*
 * Author: changzhu.feng
 * Date: 2021.04.16
 */
#pragma once

template <typename T, typename... Args>
class FUNCTION_TYPE
{
  public:
  FUNCTION_TYPE() { call_back_functions_map.clear(); };
  ~FUNCTION_TYPE() { call_back_functions_map.clear(); };

  void regFunc(string function_name,
                        std::function<T(Args...)> const& func_ptr) const {
    call_back_functions_map[function_name] = func_ptr;
  };

  void call(string function_name, Args... p) {
    call_back_functions_map[function_name](p...);
  };

  private:
  mutable map<string, std::function<T(Args...)>> call_back_functions_map;
};