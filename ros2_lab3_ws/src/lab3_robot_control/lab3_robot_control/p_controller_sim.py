#!/usr/bin/env python3
from collections import deque
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


def run_simulation(kp=5.0, dt=0.05, a_max=0.5, x_target=0.05,
                   dt_act=0.0, dt_fb=0.0, use_predictor=False, duration=6.0):
    steps = int(round(duration / dt))
    act_delay_steps = int(round(dt_act / dt))
    fb_delay_steps = int(round(dt_fb / dt))
    dt_loop = dt_act + dt_fb

    x = 0.0
    v = 0.0

    # Буфери затримок (FIFO)
    fb_buffer = deque([(0.0, 0.0)] * (fb_delay_steps + 1), maxlen=fb_delay_steps + 1)
    act_buffer = deque([0.0] * (act_delay_steps + 1), maxlen=act_delay_steps + 1)

    t_hist, x_hist, v_hist, u_hist = [], [], [], []

    for step in range(steps):
        t = step * dt

        # 1. Надходження вимірювання з енкодера із затримкою dt_feedback
        fb_buffer.append((x, v))
        x_meas, v_meas = fb_buffer[0]

        # 2. Обчислення похибки (з предиктором або без)
        if use_predictor:
            x_pred = x_meas + v_meas * dt_loop
            error = x_target - x_pred
        else:
            error = x_target - x_meas

        # 3. Закон П-регулятора (бажана швидкість сервоприводу)
        v_cmd = kp * error

        # 4. Затримка актуації dt_actuation перед подачею на привід
        act_buffer.append(v_cmd)
        v_cmd_applied = act_buffer[0]

        # 5. Фізична модель приводу з обмеженням прискорення/гальмування a_max
        a_req = (v_cmd_applied - v) / dt
        a = float(np.clip(a_req, -a_max, a_max))

        x = x + v * dt + 0.5 * a * (dt ** 2)
        v = v + a * dt

        t_hist.append(t)
        x_hist.append(x)
        v_hist.append(v)
        u_hist.append(v_cmd_applied)

    return np.array(t_hist), np.array(x_hist), np.array(v_hist), np.array(u_hist)


def compute_metrics(t, x, x_target=0.05):
    overshoot = max(0.0, (np.max(x) - x_target) / x_target * 100.0)
    tail_std = float(np.std(x[int(len(x) * 0.6):]))
    oscillating = tail_std > 0.002
    settling_time = None
    band = 0.02 * x_target
    for i in range(len(x)):
        if np.all(np.abs(x[i:] - x_target) <= band):
            settling_time = float(t[i])
            break
    return overshoot, settling_time, oscillating


class PControllerSimNode(Node):
    def __init__(self):
        super().__init__('p_controller_sim_node')
        self.declare_parameter('mode', 'batch_plots')  # ideal | delay | compensated | batch_plots
        self.declare_parameter('kp', 5.0)
        self.declare_parameter('dt', 0.05)
        self.declare_parameter('a_max', 0.5)
        self.declare_parameter('x_target', 0.05)
        self.declare_parameter('output_dir', '/ws/results')

        self.pub_pos = self.create_publisher(Float64, '/joint/position', 10)
        self.pub_vel = self.create_publisher(Float64, '/joint/velocity', 10)
        self.pub_target = self.create_publisher(Float64, '/joint/target', 10)
        self.pub_ctrl = self.create_publisher(Float64, '/joint/control_effort', 10)

        mode = self.get_parameter('mode').value
        if mode == 'batch_plots':
            self.run_full_experiment()
        else:
            self.start_realtime_stream(mode)

    def start_realtime_stream(self, mode):
        kp = float(self.get_parameter('kp').value)
        dt = float(self.get_parameter('dt').value)
        a_max = float(self.get_parameter('a_max').value)
        x_target = float(self.get_parameter('x_target').value)

        if mode == 'ideal':
            dt_act, dt_fb, pred = 0.0, 0.0, False
        elif mode == 'delay':
            dt_act, dt_fb, pred = 0.10, 0.05, False
        else:
            dt_act, dt_fb, pred = 0.10, 0.05, True

        self.t_arr, self.x_arr, self.v_arr, self.u_arr = run_simulation(
            kp=kp, dt=dt, a_max=a_max, x_target=x_target,
            dt_act=dt_act, dt_fb=dt_fb, use_predictor=pred, duration=10.0
        )
        self.idx = 0
        self.x_target = x_target
        self.get_logger().info(
            f"Запуск потокової публікації в топіки /joint/* (mode={mode}, Kp={kp}, dt_loop={dt_act+dt_fb:.2f}s)"
        )
        self.timer = self.create_timer(dt, self.timer_callback)

    def timer_callback(self):
        if self.idx >= len(self.t_arr):
            self.idx = 0
        self.pub_pos.publish(Float64(data=float(self.x_arr[self.idx])))
        self.pub_vel.publish(Float64(data=float(self.v_arr[self.idx])))
        self.pub_target.publish(Float64(data=float(self.x_target)))
        self.pub_ctrl.publish(Float64(data=float(self.u_arr[self.idx])))
        self.idx += 1

    def run_full_experiment(self):
        out_dir = self.get_parameter('output_dir').value
        os.makedirs(out_dir, exist_ok=True)

        # 1. Три основні режими (Kp=5.0, T=50мс, amax=0.5, xtarget=0.05)
        t1, x1, v1, _ = run_simulation(dt_act=0.0, dt_fb=0.0, use_predictor=False)
        t2, x2, v2, _ = run_simulation(dt_act=0.10, dt_fb=0.05, use_predictor=False)
        t3, x3, v3, _ = run_simulation(dt_act=0.10, dt_fb=0.05, use_predictor=True)

        for label, t, x in [
            ("1. Ідеальний (dt_loop=0 мс)", t1, x1),
            ("2. Із затримкою (dt_loop=150 мс, без компенсації)", t2, x2),
            ("3. Із затримкою (dt_loop=150 мс + предиктор)", t3, x3),
        ]:
            os_pct, ts, osc = compute_metrics(t, x)
            self.get_logger().info(
                f"{label} -> Перерегулювання: {os_pct:.1f}%, Час встановлення: {ts}, Автоколивання: {osc}"
            )

        # Побудова головного порівняльного графіка положення і швидкості
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        ax1.axhline(0.05, color='black', linestyle='--', linewidth=1.2, label='Ціль x_target = 0.05 рад')
        ax1.plot(t1, x1, label='1. Без затримок (Δt = 0 мс)', linewidth=2)
        ax1.plot(t2, x2, label='2. Із затримками (Δt_act=100мс, Δt_fb=50мс)', linewidth=2)
        ax1.plot(t3, x3, label='3. З лінійним предиктором (Δt_loop=150мс)', linewidth=2)
        ax1.set_ylabel('Положення x (рад)')
        ax1.set_title('Перехідний процес П-регулятора положення (Kp=5.0, T=50 мс, amax=0.5 рад/с²)')
        ax1.grid(True)
        ax1.legend()

        ax2.plot(t1, v1, label='1. Швидкість (Δt = 0 мс)', linewidth=2)
        ax2.plot(t2, v2, label='2. Швидкість (Δt_loop = 150 мс)', linewidth=2)
        ax2.plot(t3, v3, label='3. Швидкість (з предиктором)', linewidth=2)
        ax2.set_xlabel('Час t (с)')
        ax2.set_ylabel('Швидкість v (рад/с)')
        ax2.grid(True)
        ax2.legend()

        plt.tight_layout()
        main_plot = os.path.join(out_dir, 'step_response_comparison.png')
        plt.savefig(main_plot, dpi=150)
        plt.close()

        # 2. Дослідження впливу Kp, T та dt_loop на автоколивання
        fig, axes = plt.subplots(1, 3, figsize=(15, 4.5))

        for kp_val in [2.0, 5.0, 10.0]:
            t_k, x_k, _, _ = run_simulation(kp=kp_val, dt_act=0.10, dt_fb=0.05, use_predictor=False)
            axes[0].plot(t_k, x_k, label=f'Kp = {kp_val}')
        axes[0].axhline(0.05, color='k', linestyle='--')
        axes[0].set_title('Вплив коефіцієнта Kp (Δt_loop=150 мс)')
        axes[0].set_xlabel('Час (с)')
        axes[0].set_ylabel('Положення x (рад)')
        axes[0].grid(True)
        axes[0].legend()

        for T_val in [0.02, 0.05, 0.10]:
            t_T, x_T, _, _ = run_simulation(dt=T_val, dt_act=0.10, dt_fb=0.05, use_predictor=False)
            axes[1].plot(t_T, x_T, label=f'T = {int(T_val*1000)} мс')
        axes[1].axhline(0.05, color='k', linestyle='--')
        axes[1].set_title('Вплив періоду квантування T')
        axes[1].set_xlabel('Час (с)')
        axes[1].grid(True)
        axes[1].legend()

        for loop_ms in [0, 100, 150, 250]:
            dt_l = loop_ms / 1000.0
            t_d, x_d, _, _ = run_simulation(dt_act=dt_l * 0.67, dt_fb=dt_l * 0.33, use_predictor=False)
            axes[2].plot(t_d, x_d, label=f'Δt_loop = {loop_ms} мс')
        axes[2].axhline(0.05, color='k', linestyle='--')
        axes[2].set_title('Вплив сумарної затримки Δt_loop')
        axes[2].set_xlabel('Час (с)')
        axes[2].grid(True)
        axes[2].legend()

        plt.tight_layout()
        sweep_plot = os.path.join(out_dir, 'parameter_sweep.png')
        plt.savefig(sweep_plot, dpi=150)
        plt.close()

        self.get_logger().info(f"Графіки успішно збережено у {main_plot} та {sweep_plot}")


def main(args=None):
    rclpy.init(args=args)
    node = PControllerSimNode()
    if node.get_parameter('mode').value != 'batch_plots':
        rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()