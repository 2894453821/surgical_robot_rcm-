import numpy as np
import mujoco
from mujoco.viewer import launch_passive


class RCMPositionAnalyzer:
    def __init__(self, model_path):
        """RCM位置分析器"""
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        
        # 关节配置
        self.joint_names = ["uR1", "uR2", "uR3", "uR4", "uR5", "uR6", "line", "xz", 
                           "sg1", "sg2", "sg3", "sg4", "sg5", "sg6"]
        self.joint_ids = {
            name: mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in self.joint_names
        }
        
        # 关键体的ID
        self.sg6_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sg6_Link")
        self.xz_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "xz_Link") 
        self.sg1_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "sg1_Link")
        
        # 初始配置
        self.start_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        self.extended_config = [0.0314, -0.88, -0.628, 0.314, -1.51, 0, 0.1, 0, 0, 0, 0, 0, 0, 0]

    def set_joint_configuration(self, config):
        """设置关节配置"""
        for j, name in enumerate(self.joint_names):
            jid = self.joint_ids[name]
            if jid != -1 and j < len(config):
                self.data.qpos[jid] = config[j]
        mujoco.mj_forward(self.model, self.data)

    def analyze_rcm_positions(self):
        """分析各种方法下的RCM位置"""
        print("🔍 RCM位置全面分析")
        print("="*80)
        
        # 1. 初始位置分析
        print("\n📍 初始位置 (line=0):")
        self.set_joint_configuration(self.start_config)
        self._print_all_rcm_methods()
        
        # 2. 伸长后位置分析  
        print("\n📍 伸长后位置 (line=0.1):")
        self.set_joint_configuration(self.extended_config)
        self._print_all_rcm_methods()
        
        # 3. RCM在URDF中的定义
        self._print_urdf_rcm_definition()
        
        # 4. 关键点分析
        self._analyze_key_points()

    def _print_all_rcm_methods(self):
        """打印所有RCM计算方法的结果"""
        
        # 方法1：URDF中定义的RCM site
        rcm_site_pos = self._get_rcm_site_position()
        print(f"   方法1 - URDF RCM site: {rcm_site_pos}")
        
        # 方法2：基于xz_Link和sg1_Link计算 (μ=0.5)
        xz_pos = self.data.xpos[self.xz_id].copy() if self.xz_id != -1 else None
        sg1_pos = self.data.xpos[self.sg1_id].copy() if self.sg1_id != -1 else None
        if xz_pos is not None and sg1_pos is not None:
            rcm_calculated = xz_pos + 0.5 * (sg1_pos - xz_pos)
            print(f"   方法2 - 计算RCM(μ=0.5): {np.round(rcm_calculated, 6)}")
        
        # 方法3：末端执行器位置
        sg6_pos = self.data.xpos[self.sg6_id].copy() if self.sg6_id != -1 else None
        print(f"   末端执行器(sg6)位置: {np.round(sg6_pos, 6) if sg6_pos is not None else 'N/A'}")
        
        # 计算距离
        if rcm_site_pos is not None and sg6_pos is not None:
            distance = np.linalg.norm(sg6_pos - rcm_site_pos)
            print(f"   RCM到末端距离: {distance:.6f}m")

    def _get_rcm_site_position(self):
        """获取URDF中定义的RCM site位置"""
        try:
            rcm_site_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "rcm_site")
            if rcm_site_id != -1:
                return np.round(self.data.site_xpos[rcm_site_id].copy(), 6)
        except:
            pass
        return None

    def _print_urdf_rcm_definition(self):
        """打印URDF中RCM的定义"""
        print("\n📋 URDF中的RCM定义:")
        print("   在 xz_Link 中定义:")
        print('   <site name="rcm_site" pos="0 0 0.1915" size="0.02" rgba="1 0 0 0.9" type="sphere"/>')
        print("   - 相对于xz_Link的局部坐标: [0, 0, 0.1915]")
        print("   - 红色球体可视化，半径2cm")

    def _analyze_key_points(self):
        """分析关键点位置"""
        print("\n🔧 关键连杆位置:")
        
        key_bodies = [
            ("uR6_Link", "第6关节连杆"),
            ("line_Link", "直线运动连杆"),  
            ("xz_Link", "旋转连杆"),
            ("sg1_Link", "手术器械第1节"),
            ("sg6_Link", "末端执行器")
        ]
        
        for body_name, description in key_bodies:
            body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, body_name)
            if body_id != -1:
                pos = self.data.xpos[body_id]
                print(f"   {description:12s}: {np.round(pos, 6)}")

    def visualize_rcm(self, duration=30):
        """可视化RCM点和相关结构"""
        print(f"\n👁️  启动可视化 (持续{duration}秒)")
        print("   红色球体 = RCM点")
        print("   观察RCM点相对于机械臂的位置关系")
        
        viewer = launch_passive(self.model, self.data)
        
        try:
            import time
            start_time = time.time()
            while time.time() - start_time < duration:
                viewer.sync()
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("   用户中断可视化")
        finally:
            viewer.close()

    def test_rcm_stability(self):
        """测试RCM点的稳定性"""
        print("\n🧪 RCM稳定性测试:")
        print("   测试不同关节配置下RCM位置的变化")
        
        # 测试配置
        test_configs = [
            ("初始位置", self.start_config),
            ("伸长0.05m", [0.0314, -0.88, -0.628, 0.314, -1.51, 0, 0.05, 0, 0, 0, 0, 0, 0, 0]),
            ("伸长0.1m", self.extended_config),
            ("xz旋转30°", [0.0314, -0.88, -0.628, 0.314, -1.51, 0, 0.1, 0.524, 0, 0, 0, 0, 0, 0]),
        ]
        
        initial_rcm = None
        
        for name, config in test_configs:
            self.set_joint_configuration(config)
            current_rcm = self._get_rcm_site_position()
            
            if initial_rcm is None:
                initial_rcm = current_rcm.copy()
                drift = 0.0
            else:
                drift = np.linalg.norm(current_rcm - initial_rcm) if current_rcm is not None else 0.0
            
            print(f"   {name:12s}: RCM={np.round(current_rcm, 6)}, 漂移={drift:.6f}m")


# ===================== 运行分析 =====================
if __name__ == "__main__":
    try:
        model_path = r"C:\Users\Lenovo\Desktop\URDF1\urdf\mjmodel.xml"
        analyzer = RCMPositionAnalyzer(model_path)
        
        # 全面分析RCM位置
        analyzer.analyze_rcm_positions()
        
        # 测试RCM稳定性
        analyzer.test_rcm_stability()
        
        # 询问是否可视化
        response = input("\n是否启动可视化？(y/n): ").lower()
        if response == 'y':
            analyzer.visualize_rcm(duration=15)
        
    except Exception as e:
        print(f"❌ 分析失败: {str(e)}")
        import traceback
        traceback.print_exc()