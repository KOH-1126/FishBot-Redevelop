import argparse
import csv
import os
from pathlib import Path
import sqlite3
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

from .recorder import TickRecorder
from .records import Trial, TrialStore, measured_value


PAGE_SIZE = 200
DATA_HOME = Path(os.environ.get('XDG_DATA_HOME') or Path.home() / '.local' / 'share')


class CalibrationWindow:
    def __init__(self, root, store, recorder, executor):
        self.root, self.store, self.recorder, self.executor = root, store, recorder, executor
        self.pending = None
        self.page = 0
        self.feedback = tk.StringVar(value='小车停稳后开始测量，录制就绪后再移动。')
        self.distance = tk.StringVar()
        self.angle = tk.StringVar()

        root.title('FishBot 里程计标定')
        root.geometry('1060x710')
        root.minsize(790, 600)
        root.configure(bg='#f1f5f9')
        root.protocol('WM_DELETE_WINDOW', self.close)
        style = ttk.Style(root)
        style.theme_use('clam')
        style.configure('TFrame', background='#f1f5f9')
        style.configure('TLabel', background='#f1f5f9', foreground='#24354a')
        style.configure('Title.TLabel', font=('TkDefaultFont', 22, 'bold'), foreground='#142238')
        style.configure('Section.TLabel', font=('TkDefaultFont', 12, 'bold'), foreground='#142238')
        style.configure('TButton', padding=(12, 7))
        style.configure('Primary.TButton', background='#176c61', foreground='white')
        style.map('Primary.TButton', background=[('disabled', '#e1e7ed'), ('active', '#0f5b52')],
                  foreground=[('disabled', '#617185')])
        style.configure('Treeview', rowheight=31, background='white', fieldbackground='white')
        style.configure('Treeview.Heading', padding=(7, 7), foreground='#24354a')

        layout = ttk.Frame(root, padding=24)
        layout.pack(fill='both', expand=True)
        layout.columnconfigure(0, weight=1)
        layout.rowconfigure(4, weight=1)

        header = ttk.Frame(layout)
        header.grid(row=0, column=0, sticky='ew', pady=(0, 16))
        ttk.Label(header, text='FishBot 里程计标定', style='Title.TLabel').pack(side='left')
        self.connection = ttk.Label(header)
        self.connection.pack(side='right')

        controls = ttk.Frame(layout)
        controls.grid(row=1, column=0, sticky='ew', pady=(0, 8))
        self.start_button = ttk.Button(controls, text='开始测量', style='Primary.TButton', command=self.start)
        self.start_button.pack(side='left')
        self.stop_button = ttk.Button(controls, text='结束测量', command=self.stop)
        self.stop_button.pack(side='left', padx=8)
        self.import_button = ttk.Button(controls, text='导入 CSV', command=self.import_records)
        self.import_button.pack(side='right')
        self.export_button = ttk.Button(controls, text='导出 CSV…', command=self.export_records)
        self.export_button.pack(side='right', padx=8)
        ttk.Label(layout, textvariable=self.feedback, wraplength=740).grid(row=2, column=0, sticky='w')

        self.form = ttk.Frame(layout, padding=(0, 12, 0, 4))
        self.form.grid(row=3, column=0, sticky='ew')
        self.form_summary = ttk.Label(self.form, style='Section.TLabel')
        self.form_summary.grid(row=0, column=0, columnspan=6, sticky='w', pady=(0, 8))
        ttk.Label(self.form, text='实际距离 (m)').grid(row=1, column=0, sticky='w')
        self.distance_entry = ttk.Entry(self.form, width=12, textvariable=self.distance)
        self.distance_entry.grid(row=1, column=1, padx=(8, 16))
        ttk.Label(self.form, text='实际转角 (°)').grid(row=1, column=2, sticky='w')
        angle_entry = ttk.Entry(self.form, width=12, textvariable=self.angle)
        angle_entry.grid(row=1, column=3, padx=(8, 16))
        ttk.Button(self.form, text='保存条目', style='Primary.TButton',
                   command=self.save).grid(row=1, column=4)
        ttk.Button(self.form, text='放弃本次', command=self.discard).grid(row=1, column=5, padx=8)
        self.distance_entry.bind('<Return>', lambda _event: angle_entry.focus_set())
        angle_entry.bind('<Return>', lambda _event: self.save())
        ttk.Label(self.form, text='前进为正，后退为负。俯视逆时针为正，转两圈填 720 或 -720。').grid(
            row=2, column=0, columnspan=6, sticky='w', pady=(8, 0))
        self.form.grid_remove()

        records = ttk.Frame(layout)
        records.grid(row=4, column=0, sticky='nsew', pady=(16, 0))
        records.columnconfigure(0, weight=1)
        records.rowconfigure(1, weight=1)
        ttk.Label(records, text='测量记录', style='Section.TLabel').grid(row=0, column=0, sticky='w', pady=(0, 8))
        columns = ('time', 'left', 'right', 'distance', 'angle', 'samples')
        self.table = ttk.Treeview(records, columns=columns, show='headings', selectmode='browse')
        self.table.grid(row=1, column=0, sticky='nsew')
        scrollbar = ttk.Scrollbar(records, orient='vertical', command=self.table.yview)
        scrollbar.grid(row=1, column=1, sticky='ns')
        self.table.configure(yscrollcommand=scrollbar.set)
        self.table.tag_configure('alternate', background='#f4f8fb')
        for name, label, width in zip(columns,
                                      ('测量时间', '左轮 (ticks)', '右轮 (ticks)', '距离 (m)', '转角 (°)', '样本数'),
                                      (200, 125, 125, 115, 115, 80)):
            self.table.heading(name, text=label, anchor='w' if name == 'time' else 'center')
            self.table.column(name, width=width, minwidth=65, anchor='w' if name == 'time' else 'center')
        self.table.bind('<<TreeviewSelect>>', lambda _event: self.update_actions())

        footer = ttk.Frame(layout)
        footer.grid(row=5, column=0, sticky='ew', pady=(10, 0))
        self.delete_button = ttk.Button(footer, text='删除所选条目', command=self.delete)
        self.delete_button.pack(side='left')
        self.next_button = ttk.Button(footer, text='下一页', command=lambda: self.change_page(1))
        self.next_button.pack(side='right')
        self.page_label = ttk.Label(footer)
        self.page_label.pack(side='right', padx=12)
        self.previous_button = ttk.Button(footer, text='上一页', command=lambda: self.change_page(-1))
        self.previous_button.pack(side='right')
        self.refresh_table()
        self.poll()

    def poll(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        try:
            for _ in range(3):
                self.executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            self.root.destroy()
            return
        capture = self.recorder.capture
        if capture is not None:
            error = self.recorder.recording_error()
            if error:
                try:
                    self.recorder.cancel()
                except (OSError, RuntimeError) as close_error:
                    error += f' rosbag 关闭失败：{close_error}'
                self.feedback.set(error)
            elif capture.sample_count:
                left = capture.last.left - capture.first.left
                right = capture.last.right - capture.first.right
                suffix = '，小车停稳后点击结束' if capture.sample_count >= 2 else '，现在可以移动小车'
                self.feedback.set(f'录制中 · {capture.sample_count} 帧 · 左 {left:+d} / 右 {right:+d} ticks{suffix}')
        self.update_actions()
        self.root.after(25, self.poll)

    def update_actions(self):
        connected, status = self.recorder.connection_status()
        self.connection.configure(text=status, foreground='#176c61' if connected else '#92550d')
        recording = self.recorder.capture is not None
        idle = not recording and self.pending is None
        self.start_button.configure(state='normal' if idle and connected else 'disabled')
        self.stop_button.configure(state='normal' if recording else 'disabled')
        self.import_button.configure(state='normal' if idle else 'disabled')
        self.export_button.configure(state='normal' if idle and self.total else 'disabled')
        self.delete_button.configure(state='normal' if idle and self.table.selection() else 'disabled')

    def change_page(self, step):
        self.page += step
        self.refresh_table()

    def refresh_table(self):
        self.total = self.store.count()
        last = max(0, (self.total - 1) // PAGE_SIZE)
        self.page = min(max(0, self.page), last)
        self.table.delete(*self.table.get_children())
        for index, trial in enumerate(self.store.page(PAGE_SIZE, self.page * PAGE_SIZE)):
            self.table.insert('', 'end', iid=trial.trial_id,
                              tags=('alternate',) if index % 2 else (),
                              values=(trial.created_at.replace('T', ' ', 1), trial.left_ticks,
                                      trial.right_ticks, f'{trial.distance_m:.9g}', f'{trial.angle_deg:.9g}',
                                      '' if trial.sample_count is None else trial.sample_count))
        self.table.yview_moveto(0)
        self.page_label.configure(text=f'{self.page + 1} / {last + 1} 页 · 共 {self.total} 条')
        self.previous_button.configure(state='normal' if self.page else 'disabled')
        self.next_button.configure(state='normal' if self.page < last else 'disabled')
        self.update_actions()

    def start(self):
        try:
            self.recorder.start()
        except (OSError, RuntimeError) as error:
            messagebox.showerror('无法开始测量', str(error), parent=self.root)
            return
        self.feedback.set('正在等待 rosbag 的第一帧，请保持小车静止。')
        self.update_actions()

    def stop(self):
        try:
            self.pending = self.recorder.stop()
        except (OSError, RuntimeError) as error:
            self.feedback.set(str(error))
            self.update_actions()
            return
        capture = self.pending
        left = capture.last.left - capture.first.left
        right = capture.last.right - capture.first.right
        self.form_summary.configure(text=f'录制完成 · 左轮 {left:+d} ticks · 右轮 {right:+d} ticks')
        self.distance.set('')
        self.angle.set('')
        self.form.grid()
        self.feedback.set('输入本次实际测得的距离和转角，然后保存。')
        self.distance_entry.focus_set()
        self.update_actions()

    def save(self):
        if self.pending is None:
            return
        capture = self.pending
        try:
            self.store.save(Trial(capture.trial_id, capture.created_at,
                                  capture.last.left - capture.first.left,
                                  capture.last.right - capture.first.right,
                                  measured_value(self.distance.get(), '行驶距离'),
                                  measured_value(self.angle.get(), '车身转角'),
                                  capture.sample_count, capture.bag_path.name))
        except (ValueError, sqlite3.Error) as error:
            messagebox.showerror('无法保存条目', str(error), parent=self.root)
            return
        self.pending = None
        self.form.grid_remove()
        self.page = 0
        self.refresh_table()
        self.table.selection_set(capture.trial_id)
        self.feedback.set('本次测量已保存。')

    def discard(self):
        if messagebox.askyesno('放弃本次', '放弃当前未保存的测量条目？原始 rosbag 仍会保留。', parent=self.root):
            self.pending = None
            self.form.grid_remove()
            self.feedback.set('已放弃本次条目，可以重新测量。')
            self.update_actions()

    def delete(self):
        selection = self.table.selection()
        if not selection:
            return
        if messagebox.askyesno('删除条目', '删除所选的这一条测量记录？原始 rosbag 仍会保留。', parent=self.root):
            try:
                self.store.delete(selection[0])
            except sqlite3.Error as error:
                messagebox.showerror('无法删除条目', str(error), parent=self.root)
                return
            self.refresh_table()
            self.feedback.set('已删除所选条目。')

    def import_records(self):
        path = filedialog.askopenfilename(parent=self.root, title='导入测量 CSV', filetypes=[('CSV', '*.csv')])
        if not path:
            return
        try:
            added, skipped = self.store.import_csv(path)
        except (ValueError, OSError, csv.Error, sqlite3.Error) as error:
            messagebox.showerror('无法导入 CSV', str(error), parent=self.root)
            return
        self.page = 0
        self.refresh_table()
        self.feedback.set(f'已导入 {added} 条，跳过 {skipped} 条相同编号的记录。')

    def export_records(self):
        path = filedialog.asksaveasfilename(parent=self.root, title='选择 CSV 导出位置',
                                            defaultextension='.csv', initialfile='fishbot_calibration.csv',
                                            filetypes=[('CSV', '*.csv')])
        if not path:
            return
        try:
            self.store.export_csv(path)
        except (ValueError, OSError, sqlite3.Error) as error:
            messagebox.showerror('无法导出 CSV', str(error), parent=self.root)
            return
        self.feedback.set(f'已导出 {self.total} 条 · {path}')

    def close(self):
        if self.pending is not None or self.recorder.capture is not None:
            if not messagebox.askyesno('退出', '当前条目还未保存，仍然退出？', parent=self.root):
                return
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description='FishBot 里程计标定测量工具')
    parser.add_argument('--data-dir', type=Path, default=DATA_HOME / 'fishbot_odom_calibration',
                        help='测量数据库与 rosbag 的本地保存目录')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    root = tk.Tk()
    store = TrialStore(args.data_dir)
    rclpy.init()
    recorder = TickRecorder(store.directory)
    executor = SingleThreadedExecutor()
    executor.add_node(recorder)
    try:
        CalibrationWindow(root, store, recorder, executor)
        root.mainloop()
    finally:
        try:
            recorder.cancel()
        finally:
            executor.shutdown()
            recorder.destroy_node()
            rclpy.try_shutdown()
            store.close()
