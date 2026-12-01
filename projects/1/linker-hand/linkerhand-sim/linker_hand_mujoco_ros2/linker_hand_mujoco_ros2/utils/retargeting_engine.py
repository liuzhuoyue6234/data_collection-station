import json
import os

class RetargetingEngine:
    """
    通用运动学重定向引擎 (Kinematic Retargeting Engine)
    负责读取 JSON 配置文件，并将高维传感数据 (例如 20 路 ADC) 映射降维到
    目标系统的 URDF (例如 11 自由度) 或物理电机 (例如 6 自由度)。
    """
    
    def __init__(self, config_path):
        if not os.path.exists(config_path):
            raise FileNotFoundError(f"Mapping profile not found at: {config_path}")
            
        with open(config_path, 'r', encoding='utf-8') as f:
            self.config = json.load(f)
            
        self.input_dof = self.config.get("input_dof", 20)
        self.urdf_dof = self.config.get("urdf_mapping", {}).get("target_dof", 11)
        self.motor_dof = self.config.get("physical_motor_mapping", {}).get("target_dof", 6)
        
        self.urdf_rules = self.config.get("urdf_mapping", {}).get("rules", [])
        self.motor_rules = self.config.get("physical_motor_mapping", {}).get("rules", [])

    def compute_urdf(self, adc_array):
        """
        根据输入 ADC 数组计算 URDF 仿真所需的目标角度
        :param adc_array: list of floats, 长度应等于 self.input_dof
        :return: list of floats, 长度等于 self.urdf_dof
        """
        if len(adc_array) < self.input_dof:
            raise ValueError(f"Expected ADC array of length {self.input_dof}, got {len(adc_array)}")
            
        output = [0.0] * self.urdf_dof
        
        for rule in self.urdf_rules:
            idx = rule.get("target_index")
            channels = rule.get("source_adc_channels", [])
            rtype = rule.get("type", "direct")
            weights = rule.get("weight", [1.0] * len(channels))
            in_range = rule.get("input_range", [0.0, 255.0])
            out_range = rule.get("output_range", [0.0, 1.57])
            
            # Map each channel
            mapped_vals = []
            for ch in channels:
                raw_val = float(adc_array[ch])
                # Linear scale
                scaled = (raw_val - in_range[0]) / (in_range[1] - in_range[0]) * (out_range[1] - out_range[0]) + out_range[0]
                mapped_vals.append(scaled)
                
            val = 0.0
            if rtype == "direct":
                val = mapped_vals[0] * weights[0]
            elif rtype == "average" or rtype == "weighted_sum":
                val = sum(v * w for v, w in zip(mapped_vals, weights))
            elif rtype == "max":
                val = max(mapped_vals)
                
            output[idx] = val
            
        return output

    def compute_physical(self, adc_array):
        """
        根据输入 ADC 数组计算物理真机所需的目标角度/控制指令
        :param adc_array: list of floats, 长度应等于 self.input_dof
        :return: list of floats, 长度等于 self.motor_dof
        """
        if len(adc_array) < self.input_dof:
            raise ValueError(f"Expected ADC array of length {self.input_dof}, got {len(adc_array)}")
            
        output = [0.0] * self.motor_dof
        
        for rule in self.motor_rules:
            idx = rule.get("motor_id")
            channels = rule.get("source_adc_channels", [])
            rtype = rule.get("type", "direct")
            weights = rule.get("weight", [1.0] * len(channels))
            in_range = rule.get("input_range", [0.0, 255.0])
            out_range = rule.get("output_range", [0.0, 1024.0]) # Example physical range
            
            mapped_vals = []
            for ch in channels:
                raw_val = float(adc_array[ch])
                scaled = (raw_val - in_range[0]) / (in_range[1] - in_range[0]) * (out_range[1] - out_range[0]) + out_range[0]
                mapped_vals.append(scaled)
            
            val = 0.0
            if rtype == "direct":
                val = mapped_vals[0] * weights[0]
            elif rtype == "average" or rtype == "weighted_sum":
                val = sum(v * w for v, w in zip(mapped_vals, weights))
            elif rtype == "max":
                val = max(mapped_vals)
                
            output[idx] = val
            
        return output
