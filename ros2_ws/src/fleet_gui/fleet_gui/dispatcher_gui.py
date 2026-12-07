"""A small window for the fleet dispatcher.

Shows what every robot is doing and what's waiting in the queue (from
/fleet/status), and lets you submit tasks (/fleet/submit_task) and recall
the fleet (/fleet/recall). It only talks to the dispatcher, never to the
robots, so it works the same whatever is behind the dispatcher.

ROS and Tkinter both want to own the main loop, so Tkinter keeps it and calls
rclpy.spin_once every 50 ms. All ROS callbacks therefore run on the Tk thread
and can update widgets directly.
"""
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

from fleet_interfaces.msg import FleetStatus
from fleet_interfaces.srv import SubmitTask

STATE_COLORS = {
    'working': '#1f6feb',
    'homing': '#9a6700',
    'home': '#1a7f37',
    'idle': '#57606a',
    'offline': '#cf222e',
}


class DispatcherGui(Node):

    def __init__(self, root):
        super().__init__('dispatcher_gui')
        self.root = root
        self.submit_client = self.create_client(SubmitTask, '/fleet/submit_task')
        self.recall_client = self.create_client(Trigger, '/fleet/recall')
        self.create_subscription(
            FleetStatus, '/fleet/status', self._on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._last_status_time = None
        self._build_ui()
        self.root.after(1000, self._check_connection)

    # ---- layout ------------------------------------------------------------

    def _build_ui(self):
        root = self.root
        root.title('Fleet Dispatcher')
        root.minsize(460, 0)
        pad = {'padx': 10, 'pady': (10, 0)}

        robots = ttk.LabelFrame(root, text='Robots')
        robots.pack(fill='x', **pad)
        self.robot_tree = ttk.Treeview(
            robots, columns=('state', 'task'), show='headings', height=3)
        for col, title, width in (('state', 'State', 90), ('task', 'Task', 260)):
            self.robot_tree.heading(col, text=title, anchor='w')
            self.robot_tree.column(col, width=width, anchor='w')
        self.robot_tree.heading('#0', text='Robot')
        self.robot_tree.configure(show=('tree', 'headings'))
        self.robot_tree.column('#0', width=90)
        for state, color in STATE_COLORS.items():
            self.robot_tree.tag_configure(state, foreground=color)
        self.robot_tree.pack(fill='x', padx=6, pady=6)

        queue = ttk.LabelFrame(root, text='Queue')
        queue.pack(fill='both', expand=True, **pad)
        self.queue_tree = ttk.Treeview(
            queue, columns=('dest', 'priority', 'override'), show='tree headings', height=5)
        self.queue_tree.heading('#0', text='Task', anchor='w')
        self.queue_tree.column('#0', width=90)
        for col, title, width in (('dest', 'Destination', 140), ('priority', 'Priority', 70),
                                  ('override', 'Override', 70)):
            self.queue_tree.heading(col, text=title, anchor='w')
            self.queue_tree.column(col, width=width, anchor='w')
        self.queue_tree.pack(fill='both', expand=True, padx=6, pady=6)

        new = ttk.LabelFrame(root, text='New task')
        new.pack(fill='x', **pad)
        ttk.Label(new, text='Destination').grid(row=0, column=0, sticky='w', padx=6, pady=6)
        self.dest_var = tk.StringVar()
        self.dest_box = ttk.Combobox(new, textvariable=self.dest_var, state='readonly', width=16)
        self.dest_box.grid(row=0, column=1, sticky='w', pady=6)
        ttk.Label(new, text='Priority').grid(row=0, column=2, sticky='w', padx=(12, 6))
        self.priority_var = tk.IntVar(value=1)
        ttk.Spinbox(new, from_=0, to=100, width=5, textvariable=self.priority_var).grid(
            row=0, column=3, sticky='w')
        self.override_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(new, text='Override', variable=self.override_var).grid(
            row=0, column=4, sticky='w', padx=12)
        self.submit_btn = ttk.Button(new, text='Submit', command=self._submit)
        self.submit_btn.grid(row=0, column=5, sticky='e', padx=6)
        new.columnconfigure(5, weight=1)

        bottom = ttk.Frame(root)
        bottom.pack(fill='x', padx=10, pady=10)
        self.recall_btn = tk.Button(
            bottom, text='Recall all robots', command=self._recall,
            bg='#cf222e', fg='white', activebackground='#a40e26', activeforeground='white')
        self.recall_btn.pack(side='right')
        self.message_var = tk.StringVar(value='Waiting for the dispatcher...')
        ttk.Label(bottom, textvariable=self.message_var, foreground='#57606a').pack(
            side='left', fill='x', expand=True)

    # ---- status in ---------------------------------------------------------

    def _on_status(self, msg):
        self._last_status_time = self.get_clock().now()

        self.robot_tree.delete(*self.robot_tree.get_children())
        for robot in msg.robots:
            task = f'{robot.task.id} -> {robot.task.destination}' if robot.task.id else ''
            self.robot_tree.insert('', 'end', text=robot.name,
                                   values=(robot.state, task), tags=(robot.state,))
        self.robot_tree.configure(height=max(1, len(msg.robots)))

        self.queue_tree.delete(*self.queue_tree.get_children())
        for task in msg.queue:
            self.queue_tree.insert('', 'end', text=task.id, values=(
                task.destination, task.priority, 'yes' if task.override else ''))

        positions = list(msg.positions)
        if list(self.dest_box['values']) != positions:
            self.dest_box['values'] = positions
            if self.dest_var.get() not in positions and positions:
                # Default to a real destination rather than someone's home.
                tasks = [p for p in positions if not p.startswith('home_')]
                self.dest_var.set((tasks or positions)[0])

    def _check_connection(self):
        """Grey out the controls if the dispatcher isn't running."""
        up = self.submit_client.service_is_ready()
        state = 'normal' if up else 'disabled'
        self.submit_btn.configure(state=state)
        self.recall_btn.configure(state=state)
        if not up:
            self.message_var.set('Dispatcher not running')
        elif self.message_var.get() in ('Dispatcher not running', 'Waiting for the dispatcher...'):
            self.message_var.set('Connected')
        self.root.after(1000, self._check_connection)

    # ---- commands out ------------------------------------------------------

    def _submit(self):
        if not self.dest_var.get():
            self.message_var.set('Pick a destination first')
            return
        try:
            priority = int(self.priority_var.get())
        except (tk.TclError, ValueError):
            self.message_var.set('Priority must be a whole number')
            return
        request = SubmitTask.Request(destination=self.dest_var.get(), priority=priority,
                                     override=self.override_var.get())
        self.submit_client.call_async(request).add_done_callback(self._on_submit_done)
        self.override_var.set(False)  # an override is a one-off, don't leave it armed

    def _on_submit_done(self, future):
        response = future.result()
        if response is None:
            self.message_var.set('Submit failed: no answer from the dispatcher')
        elif response.accepted:
            self.message_var.set(f'{response.task_id}: {response.message}')
        else:
            self.message_var.set(f'Rejected: {response.message}')

    def _recall(self):
        self.recall_client.call_async(Trigger.Request()).add_done_callback(
            lambda f: self.message_var.set(
                f.result().message if f.result() else 'Recall failed: no answer'))


def main(args=None):
    rclpy.init(args=args)
    root = tk.Tk()
    node = DispatcherGui(root)

    def spin():
        rclpy.spin_once(node, timeout_sec=0)
        root.after(50, spin)

    def close():
        node.destroy_node()
        rclpy.try_shutdown()
        root.destroy()

    root.protocol('WM_DELETE_WINDOW', close)
    root.after(50, spin)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        close()


if __name__ == '__main__':
    main()
