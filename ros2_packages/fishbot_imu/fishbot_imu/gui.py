import argparse
import fcntl
import math
import os
from pathlib import Path
import shutil
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import rclpy
from rclpy.executors import ExternalShutdownException, ShutdownException
from rclpy.utilities import remove_ros_args

from .gyro import STREAM_TIMEOUT_S, subtract_bias
from .rotation import RotationCapture, read_trials, write_trials
from .wifi_gyro import TOPIC, WifiGyroStream


class CalibrationWindow:
    def __init__(self, root, topic, output_dir, z_sign):
        self.root = root
        self.topic = topic
        self.output_dir = output_dir
        self.z_sign = z_sign
        self.index = output_dir / 'trials.csv'
        self.trials = read_trials(self.index)
        self.stream = self.capture = self.pending = None
        self.last_timestamp = None
        self.poll_job = None
        self.feedback = tk.StringVar(value='等待 Wi-Fi IMU 数据。')
        self.status = tk.StringVar(value='等待连接')
        self.angle = tk.StringVar()

        root.title('FishBot IMU 转角标定')
        root.geometry('920x565')
        root.minsize(775, 485)
        root.protocol('WM_DELETE_WINDOW', self.close)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('Title.TLabel', font=('TkDefaultFont', 20, 'bold'), foreground='#142238')
        style.configure('TButton', padding=(12, 6))
        style.configure('Primary.TButton', background='#176c61', foreground='white')
        style.map('Primary.TButton', background=[('disabled', '#e1e7ed'), ('active', '#0f5b52')],
                  foreground=[('disabled', '#617185')])
        style.configure('Treeview', rowheight=28)

        layout = ttk.Frame(root, padding=20)
        layout.pack(fill='both', expand=True)
        header = ttk.Frame(layout)
        header.pack(fill='x')
        ttk.Label(header, text='FishBot IMU 转角标定', style='Title.TLabel').pack(side='left')
        ttk.Label(header, textvariable=self.status).pack(side='right')
        ttk.Label(layout, text='Step 6 · ±360°、±1080°、±1800°，每个方向各测两次').pack(
            anchor='w', pady=(5, 12))

        controls = ttk.Frame(layout)
        controls.pack(fill='x')
        self.start_button = ttk.Button(controls, text='开始测量', style='Primary.TButton', command=self.start)
        self.start_button.pack(side='left')
        self.stop_button = ttk.Button(controls, text='结束测量', command=self.stop)
        self.stop_button.pack(side='left', padx=8)
        self.connect_button = ttk.Button(controls, text='重新订阅', command=self.connect)
        self.connect_button.pack(side='right')
        ttk.Label(layout, textvariable=self.feedback, wraplength=730).pack(anchor='w', pady=(10, 4))

        self.form = ttk.Frame(layout)
        self.form.pack(fill='x', pady=(4, 10))
        ttk.Label(self.form, text='实际累计转角 (°)').pack(side='left')
        self.angle_entry = ttk.Entry(self.form, width=13, textvariable=self.angle)
        self.angle_entry.pack(side='left', padx=8)
        self.angle_entry.bind('<Return>', lambda _event: self.save())
        self.save_button = ttk.Button(self.form, text='保存条目', style='Primary.TButton', command=self.save)
        self.save_button.pack(side='left')
        self.discard_button = ttk.Button(self.form, text='放弃本次', command=self.discard)
        self.discard_button.pack(side='left', padx=8)
        ttk.Label(self.form, text='俯视逆时针为正').pack(side='left')

        records = ttk.Frame(layout)
        records.pack(fill='both', expand=True)
        columns = ('time', 'truth', 'integral', 'peak', 'duration', 'samples')
        self.table = ttk.Treeview(records, columns=columns, show='headings', selectmode='browse')
        self.table.pack(side='left', fill='both', expand=True)
        scrollbar = ttk.Scrollbar(records, orient='vertical', command=self.table.yview)
        scrollbar.pack(side='right', fill='y')
        self.table.configure(yscrollcommand=scrollbar.set)
        self.table.tag_configure('alternate', background='#f1f6f9')
        for name, label, width in zip(columns, ('测量时间', '实测转角 (°)', 'IMU 积分 (°)',
                                               '峰值 (°/s)', '时长 (s)', '帧数'),
                                      (170, 115, 115, 110, 85, 75)):
            self.table.heading(name, text=label)
            self.table.column(name, width=width, minwidth=65, anchor='center')
        self.table.bind('<<TreeviewSelect>>', lambda _event: self.update_actions())

        footer = ttk.Frame(layout)
        footer.pack(fill='x', pady=(10, 0))
        self.delete_button = ttk.Button(footer, text='删除所选条目', command=self.delete)
        self.delete_button.pack(side='left')
        self.export_button = ttk.Button(footer, text='导出汇总 CSV…', command=self.export)
        self.export_button.pack(side='left', padx=8)
        self.total = ttk.Label(footer)
        self.total.pack(side='right')
        ttk.Label(layout, text=f'保存位置  {output_dir}', wraplength=730).pack(anchor='w', pady=(8, 0))
        self.refresh_table()
        self.connect()
        self.poll()

    def connect(self):
        if self.capture is not None:
            return
        self.close_stream()
        try:
            self.stream = WifiGyroStream(self.topic)
        except (RuntimeError, ValueError) as error:
            self.status.set('IMU 未连接')
            self.feedback.set(f'无法订阅 {self.topic} · {error}')
        else:
            self.last_received = time.monotonic()
            self.awaiting_first_sample = True
            self.status.set('等待 Wi-Fi IMU 样本')
            self.feedback.set(f'等待 {self.topic}，请确认小车与 Agent 已连接。')
        self.update_actions()

    def close_stream(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
        self.last_timestamp = None

    def poll(self):
        self.poll_job = None
        if self.stream is not None:
            try:
                for stamp, rates, row in self.stream.read():
                    if self.awaiting_first_sample:
                        self.awaiting_first_sample = False
                        self.feedback.set('小车停稳后点击开始测量。')
                    if self.last_timestamp is not None:
                        gap = stamp - self.last_timestamp
                        if gap <= 0:
                            raise ValueError('ESP32 时间戳未递增，主控可能已重启。')
                        if self.capture is not None and self.capture.sample_count and gap > 0.05:
                            raise ValueError(f'IMU 采样间隔达 {gap * 1000:.1f} ms，请重新测量。')
                    self.last_timestamp = stamp
                    self.last_received = time.monotonic()
                    self.yaw_rate = math.degrees(self.z_sign * subtract_bias(rates)[2])
                    if self.capture is not None:
                        self.capture.append(stamp, rates, row)
                if time.monotonic() - self.last_received > STREAM_TIMEOUT_S:
                    if self.capture is not None:
                        raise ValueError('连续 3 秒未收到 IMU 数据，请检查小车 Wi-Fi 和 Agent。')
                    self.last_timestamp = None
                    self.status.set('等待 Wi-Fi IMU 样本')
            except (ExternalShutdownException, ShutdownException):
                self.root.quit()
                return
            except (OSError, ValueError) as error:
                self.last_timestamp = None
                detail = str(error)
                if self.capture is not None:
                    detail += f' 本次中断，样本保留在 {self.capture.partial_path.name}。'
                    try:
                        self.capture.close()
                    except OSError as close_error:
                        detail += f' 写入失败：{close_error}'
                    self.capture = None
                self.status.set('IMU 数据中断')
                self.feedback.set(detail)
            else:
                if self.last_timestamp is not None:
                    self.status.set(f'IMU 已连接 · Z {self.yaw_rate:+.1f}°/s')
                if self.capture is not None and self.capture.sample_count:
                    c = self.capture
                    self.feedback.set(f'录制中 · {c.duration:.1f} s · {c.sample_count} 帧 · '
                                      '转动前留几秒静止，转完对齐参考线并停稳几秒。')
        self.update_actions()
        self.poll_job = self.root.after(20, self.poll)

    def update_actions(self):
        recording = self.capture is not None
        pending = self.pending is not None
        idle = not recording and not pending
        for widget, enabled in (
            (self.start_button, idle and self.last_timestamp is not None), (self.stop_button, recording),
            (self.connect_button, idle), (self.angle_entry, pending), (self.save_button, pending),
            (self.discard_button, pending), (self.export_button, idle and self.trials),
            (self.delete_button, idle and self.table.selection()),
        ):
            widget.state(['!disabled'] if enabled else ['disabled'])

    def refresh_table(self):
        self.table.delete(*self.table.get_children())
        for index, row in enumerate(reversed(self.trials)):
            self.table.insert('', 'end', iid=row['samples_file'], tags=('alternate',) if index % 2 else (),
                              values=(row['created_at'][:19].replace('T', ' '),
                                      f"{float(row['angle_deg']):+g}",
                                      f"{math.degrees(float(row['imu_angle_rad'])):+.2f}",
                                      f"{float(row['peak_abs_raw_z_deg_s']):.1f}",
                                      f"{float(row['duration_s']):.1f}", row['sample_count']))
        self.total.configure(text=f'已保存 {len(self.trials)} 条')
        self.update_actions()

    def start(self):
        try:
            self.capture = RotationCapture(self.output_dir, self.z_sign)
        except OSError as error:
            self.feedback.set(f'无法开始测量 · {error}')
            return
        self.feedback.set('等待本次第一帧，请保持小车静止。')
        self.update_actions()

    def stop(self):
        capture, self.capture = self.capture, None
        try:
            capture.finish()
        except (OSError, ValueError) as error:
            self.feedback.set(f'{error} 样本路径：{capture.partial_path.name}')
        else:
            self.pending = capture
            self.angle.set('')
            peak = math.degrees(capture.peak_raw_z)
            details = [f'录制完成 · {capture.sample_count} 帧 · IMU 积分 {math.degrees(capture.integral):+.2f}°',
                       f'峰值 {peak:.1f}°/s · 最大间隔 {capture.max_gap * 1000:.1f} ms']
            if peak >= 250.0:
                details.append('达到标称量程，建议降低速度后重测。')
            self.feedback.set(' · '.join(details))
        self.update_actions()
        if self.pending is not None:
            self.angle_entry.focus_set()

    def save(self):
        if self.pending is None:
            return
        try:
            row = self.pending.trial_row(self.angle.get())
            reversed_sign = float(row['angle_rad']) * self.pending.integral < 0
            if reversed_sign and not messagebox.askyesno(
                    '积分方向与实测方向相反', '请检查角度正负和 IMU 的 Z 轴方向。仍保存此条？', parent=self.root):
                return
            self.save_trials([*self.trials, row])
        except (OSError, ValueError) as error:
            messagebox.showerror('无法保存条目', str(error), parent=self.root)
            return
        self.pending = None
        self.refresh_table()
        self.table.selection_set(row['samples_file'])
        self.feedback.set('本次测量已保存。小车停稳后可开始下一次。')

    def discard(self):
        self.pending = None
        self.feedback.set('本次未计入汇总，逐帧 CSV 已保留。')
        self.update_actions()

    def delete(self):
        selection = self.table.selection()
        if not selection or not messagebox.askyesno(
                '删除条目', '从汇总中删除这条记录？逐帧 CSV 会保留。', parent=self.root):
            return
        try:
            self.save_trials([row for row in self.trials if row['samples_file'] != selection[0]])
        except OSError as error:
            messagebox.showerror('无法删除条目', str(error), parent=self.root)
            return
        self.refresh_table()

    def save_trials(self, rows):
        write_trials(self.index, rows)
        self.trials = rows

    def export(self):
        file = filedialog.asksaveasfilename(parent=self.root, title='导出测量汇总',
                                            defaultextension='.csv', initialfile='imu_rotation_trials.csv',
                                            filetypes=[('CSV', '*.csv')])
        if file and Path(file).resolve() != self.index:
            try:
                shutil.copyfile(self.index, file)
            except OSError as error:
                messagebox.showerror('无法导出汇总', str(error), parent=self.root)

    def close(self):
        if (self.capture is not None or self.pending is not None) and not messagebox.askyesno(
                '退出', '当前测量尚未保存到汇总。仍然退出？', parent=self.root):
            return
        self.stop_polling()
        self.root.destroy()

    def stop_polling(self):
        if self.poll_job is not None:
            self.root.after_cancel(self.poll_job)
            self.poll_job = None

    def cleanup(self):
        self.stop_polling()
        try:
            if self.capture is not None:
                self.capture.close()
        finally:
            self.close_stream()


def main():
    parser = argparse.ArgumentParser(description='FishBot IMU Step 6 转角采集工具')
    parser.add_argument('--topic', default=TOPIC, help='Wi-Fi IMU 采样 ROS 2 话题')
    parser.add_argument('--output-dir', type=Path, default=Path('data/imu/step6'), help='测量保存目录')
    parser.add_argument('--z-sign', type=int, choices=(-1, 1), default=1, help='芯片 Z 到车体 Z 的方向')
    args = parser.parse_args(remove_ros_args()[1:])
    output_dir = args.output_dir.expanduser().resolve()
    root = tk.Tk()
    window = directory_fd = None
    rclpy.init()
    try:
        output_dir.mkdir(parents=True, exist_ok=True)
        directory_fd = os.open(output_dir, os.O_RDONLY | os.O_DIRECTORY)
        try:
            fcntl.flock(directory_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError(f'另一个采集窗口正在使用 {output_dir}') from error
        window = CalibrationWindow(root, args.topic, output_dir, args.z_sign)
        root.mainloop()
    except (OSError, ValueError) as error:
        root.withdraw()
        messagebox.showerror('无法打开 IMU 采集工具', str(error), parent=root)
        return 1
    finally:
        try:
            if window is not None:
                window.cleanup()
        finally:
            if directory_fd is not None:
                os.close(directory_fd)
            rclpy.try_shutdown()
    return 0
