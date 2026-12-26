"""现场应用配置。修改后重新启动 Python，并使用同一组配置重新观察。"""
from python.jaka_edg import Tuning

# 只修改实际需要调整的项即可。两侧独立，可使用不同阻尼和死区。
LEFT = Tuning(mass_kg=41, damping_Nsm=1640, deadband_N=2, speed_mm_s=3)
RIGHT = Tuning(mass_kg=41, damping_Nsm=1640, deadband_N=2, speed_mm_s=3)
DISPLAY_HZ = 2
