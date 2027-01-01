# 双轴本地仿真

从工程根目录运行 `python -B simulation/motor_sim.py` 查看 CSV 轨迹。运行 `python -B simulation/test_motor_sim.py` 检查状态切换。只依赖 Python 3 标准库，不向硬件发数据，也不需要串口或网络。尚未验证 SimMaster 的脚本接口。

```python
from simulation.motor_sim import Simulation

sim = Simulation()
sim.request(1, 30, 400)
sim.request(2, -15, 800)
sim.tick(400)
print(sim.state.value, sim.status(1), sim.status(2))
sim.set_online(2, False)
print(sim.reason)
```

- request 的参数是虚拟轴编号、相对角度和虚拟时长（毫秒）。同一轴忙碌或全局停止时返回 False，参数非法抛出 ValueError。
- tick 推进虚拟时间，按时间线性插值。没有惯性、接触、力矩或串口时延模型。角度显示为累计值。
- 全部请求完成后进入 done。stop 或任一轴掉线都冻结两个角度，清空未完成请求。恢复在线后仍需 reset，不续跑。
- 这里的 done 只代表虚拟角度插值结束，与固件 LOAD_Is_Done 无关。仿真支持负角度，不改变固件中的参数限制。

固件的 LOAD_Motor_GetStatus(id, &status) 返回 1 仅表示已复制快照。position_rad 和 velocity_rad_s 分别用弧度和弧度每秒，fresh 判断当前反馈是否新鲜，online 是较宽的观察窗口。fault 是单路故障，整机锁定原因用 LOAD_GetStopReason 查询。
