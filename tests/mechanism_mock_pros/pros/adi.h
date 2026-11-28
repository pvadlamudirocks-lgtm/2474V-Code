#pragma once
namespace pros{enum adi_port_config_e_t{E_ADI_DIGITAL_OUT=3};namespace c{inline int adi_raw=-1,adi_port=0;inline int adi_port_set_config(int p,adi_port_config_e_t){adi_port=p;return 1;}inline int adi_port_set_value(int p,int value){adi_port=p;adi_raw=value;return 1;}}}
