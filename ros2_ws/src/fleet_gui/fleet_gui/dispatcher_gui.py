"""A small window for the fleet dispatcher.

Dispatch tab: what every robot is doing and what's waiting in the queue (from
/fleet/status), a form to submit tasks (/fleet/submit_task), and a button to
recall the fleet (/fleet/recall).

Positions tab: the position registry. Add, move and remove named places
(/fleet/set_position, /fleet/remove_position). Coordinates can be typed, or
picked by clicking the map in RViz with its "Publish Point" tool.

The window only talks to the dispatcher, never to the robots, so it works the
same whatever is behind the dispatcher.

ROS and Tkinter both want to own the main loop, so Tkinter keeps it and calls
rclpy.spin_once every 50 ms. All ROS callbacks therefore run on the Tk thread
and can update widgets directly.
"""
import math
import tkinter as tk
from tkinter import ttk

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger

from fleet_interfaces.msg import FleetStatus
from fleet_interfaces.srv import RemovePosition, SetPosition, SubmitTask

STATE_COLORS = {
    'working': '#1f6feb',
    'homing': '#9a6700',
    'home': '#1a7f37',
    'idle': '#57606a',
    'offline': '#cf222e',
}
MUTED = '#57606a'
OLD_DISPATCHER = 'Position editing unavailable: restart the dispatcher (Nav2 launch)'


class DispatcherGui(Node):

    def __init__(self, root):
        super().__init__('dispatcher_gui')
        self.root = root
        self.submit_client = self.create_client(SubmitTask, '/fleet/submit_task')
        self.recall_client = self.create_client(Trigger, '/fleet/recall')
        self.set_position_client = self.create_client(SetPosition, '/fleet/set_position')
        self.remove_position_client = self.create_client(RemovePosition, '/fleet/remove_position')
        self.create_subscription(
            FleetStatus, '/fleet/status', self._on_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # RViz's Publish Point tool publishes on /clicked_point, or /<robot>/clicked_point
        # in a namespaced RViz. Robot names come from the status, so subscribe as they appear.
        self._click_topics = set()
        self._subscribe_clicks('/clicked_point')

        self._positions = []  # latest PositionInfo list from the dispatcher
        self._build_ui()
        self.root.after(1000, self._check_connection)

    # ---- layout ------------------------------------------------------------

    def _build_ui(self):
        root = self.root
        root.title('Fleet Dispatcher')
        root.minsize(520, 0)

        self.tabs = ttk.Notebook(root)
        self.tabs.pack(fill='both', expand=True, padx=10, pady=(10, 0))
        dispatch = ttk.Frame(self.tabs)
        positions = ttk.Frame(self.tabs)
        self.tabs.add(dispatch, text='Dispatch')
        self.tabs.add(positions, text='Positions')
        self.positions_tab = positions
        self._build_dispatch_tab(dispatch)
        self._build_positions_tab(positions)

        bottom = ttk.Frame(root)
        bottom.pack(fill='x', padx=10, pady=10)
        self.recall_btn = tk.Button(
            bottom, text='Recall all robots', command=self._recall,
            bg='#cf222e', fg='white', activebackground='#a40e26', activeforeground='white')
        self.recall_btn.pack(side='right')
        self.message_var = tk.StringVar(value='Waiting for the dispatcher...')
        ttk.Label(bottom, textvariable=self.message_var, foreground=MUTED).pack(
            side='left', fill='x', expand=True)

    def _build_dispatch_tab(self, tab):
        pad = {'padx': 6, 'pady': (6, 0)}

        robots = ttk.LabelFrame(tab, text='Robots')
        robots.pack(fill='x', **pad)
        self.robot_tree = self._tree(robots, [('#0', 'Robot', 90), ('state', 'State', 90),
                                              ('task', 'Task', 280)], height=3)
        for state, color in STATE_COLORS.items():
            self.robot_tree.tag_configure(state, foreground=color)
        self.robot_tree.pack(fill='x', padx=6, pady=6)

        queue = ttk.LabelFrame(tab, text='Queue')
        queue.pack(fill='both', expand=True, **pad)
        self.queue_tree = self._tree(queue, [('#0', 'Task', 90), ('dest', 'Destination', 150),
                                             ('priority', 'Priority', 70),
                                             ('override', 'Override', 70)], height=5)
        self.queue_tree.pack(fill='both', expand=True, padx=6, pady=6)

        new = ttk.LabelFrame(tab, text='New task')
        new.pack(fill='x', padx=6, pady=6)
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

    def _build_positions_tab(self, tab):
        listing = ttk.LabelFrame(tab, text='Registry')
        listing.pack(fill='both', expand=True, padx=6, pady=(6, 0))
        self.position_tree = self._tree(listing, [('#0', 'Label', 130), ('x', 'X (m)', 80),
                                                  ('y', 'Y (m)', 80),
                                                  ('heading', 'Heading (°)', 90),
                                                  ('note', '', 110)], height=7)
        self.position_tree.tag_configure('home', foreground=MUTED)
        self.position_tree.pack(fill='both', expand=True, padx=6, pady=6)
        self.position_tree.bind('<<TreeviewSelect>>', self._on_position_selected)

        form = ttk.LabelFrame(tab, text='Add or move a position')
        form.pack(fill='x', padx=6, pady=6)
        self.label_var, self.x_var, self.y_var = tk.StringVar(), tk.StringVar(), tk.StringVar()
        self.heading_var = tk.StringVar(value='0')
        fields = [('Label', self.label_var, 14), ('X', self.x_var, 7),
                  ('Y', self.y_var, 7), ('Heading °', self.heading_var, 6)]
        for col, (text, var, width) in enumerate(fields):
            ttk.Label(form, text=text).grid(row=0, column=col * 2, sticky='w',
                                            padx=(6 if col == 0 else 10, 4), pady=6)
            ttk.Entry(form, textvariable=var, width=width).grid(row=0, column=col * 2 + 1,
                                                                sticky='w')
        buttons = ttk.Frame(form)
        buttons.grid(row=1, column=0, columnspan=8, sticky='ew', padx=6, pady=(0, 6))
        self.save_btn = ttk.Button(buttons, text='Save', command=self._save_position)
        self.save_btn.pack(side='left')
        self.remove_btn = ttk.Button(buttons, text='Remove', command=self._remove_position)
        self.remove_btn.pack(side='left', padx=6)
        ttk.Button(buttons, text='Clear', command=self._clear_form).pack(side='left')
        ttk.Label(form, foreground=MUTED, wraplength=480, justify='left',
                  text='Tip: in RViz, pick the "Publish Point" tool and click the map '
                       'to fill in X and Y. Heading 0° faces +x, 90° faces +y.').grid(
            row=2, column=0, columnspan=8, sticky='w', padx=6, pady=(0, 6))

    def _tree(self, parent, columns, height):
        """A Treeview whose first column ('#0') is the row label."""
        tree = ttk.Treeview(parent, columns=[c for c, _, _ in columns[1:]],
                            show='tree headings', height=height)
        for col, title, width in columns:
            tree.heading(col, text=title, anchor='w')
            tree.column(col, width=width, anchor='w', stretch=(col != '#0'))
        return tree

    # ---- status in ---------------------------------------------------------

    def _on_status(self, msg):
        self.robot_tree.delete(*self.robot_tree.get_children())
        for robot in msg.robots:
            task = f'{robot.task.id} -> {robot.task.destination}' if robot.task.id else ''
            self.robot_tree.insert('', 'end', text=robot.name,
                                   values=(robot.state, task), tags=(robot.state,))
            self._subscribe_clicks(f'/{robot.name}/clicked_point')
        self.robot_tree.configure(height=max(1, len(msg.robots)))

        self.queue_tree.delete(*self.queue_tree.get_children())
        for task in msg.queue:
            self.queue_tree.insert('', 'end', text=task.id, values=(
                task.destination, task.priority, 'yes' if task.override else ''))

        if [_key(p) for p in msg.positions] != [_key(p) for p in self._positions]:
            self._positions = list(msg.positions)
            self._refresh_positions()

    def _refresh_positions(self):
        labels = [p.label for p in self._positions]
        self.dest_box['values'] = labels
        if self.dest_var.get() not in labels and labels:
            # Default to a real destination rather than someone's home.
            tasks = [p.label for p in self._positions if not p.is_home]
            self.dest_var.set((tasks or labels)[0])

        selected = self._selected_label()
        self.position_tree.delete(*self.position_tree.get_children())
        for p in self._positions:
            self.position_tree.insert(
                '', 'end', iid=p.label, text=p.label,
                values=(f'{p.x:.2f}', f'{p.y:.2f}', f'{math.degrees(p.yaw):.0f}',
                        'from robots.yaml' if p.is_home else ''),
                tags=('home',) if p.is_home else ())
        if selected in labels:
            self.position_tree.selection_set(selected)

    def _check_connection(self):
        """Grey out the controls if the dispatcher isn't running."""
        up = self.submit_client.service_is_ready()
        # An older dispatcher (started before position editing was built) has the
        # task services but not these; say so instead of letting Save hang silently.
        editing = (self.set_position_client.service_is_ready()
                   and self.remove_position_client.service_is_ready())
        for button in (self.submit_btn, self.recall_btn):
            button.configure(state='normal' if up else 'disabled')
        for button in (self.save_btn, self.remove_btn):
            button.configure(state='normal' if editing else 'disabled')
        idle_messages = ('Dispatcher not running', 'Waiting for the dispatcher...', 'Connected',
                         OLD_DISPATCHER)
        if not up:
            self.message_var.set('Dispatcher not running')
        elif not editing:
            self.message_var.set(OLD_DISPATCHER)
        elif self.message_var.get() in idle_messages:
            self.message_var.set('Connected')
        self.root.after(1000, self._check_connection)

    # ---- RViz clicks -------------------------------------------------------

    def _subscribe_clicks(self, topic):
        if topic not in self._click_topics:
            self._click_topics.add(topic)
            self.create_subscription(PointStamped, topic, self._on_click, 10)

    def _on_click(self, msg):
        if msg.header.frame_id not in ('map', '/map'):
            self.message_var.set(f'Ignored a click in frame "{msg.header.frame_id}"; '
                                 'set RViz\'s fixed frame to map')
            return
        self.x_var.set(f'{msg.point.x:.2f}')
        self.y_var.set(f'{msg.point.y:.2f}')
        self.tabs.select(self.positions_tab)
        self.message_var.set(f'Picked ({msg.point.x:.2f}, {msg.point.y:.2f}) from RViz')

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

    def _on_position_selected(self, _event):
        label = self._selected_label()
        position = next((p for p in self._positions if p.label == label), None)
        if position is None:
            return
        self.label_var.set(position.label)
        self.x_var.set(f'{position.x:.2f}')
        self.y_var.set(f'{position.y:.2f}')
        self.heading_var.set(f'{math.degrees(position.yaw):.0f}')

    def _save_position(self):
        try:
            x, y = float(self.x_var.get()), float(self.y_var.get())
            yaw = math.radians(float(self.heading_var.get() or 0))
        except ValueError:
            self.message_var.set('X, Y and heading must be numbers')
            return
        request = SetPosition.Request(label=self.label_var.get().strip(), x=x, y=y, yaw=yaw)
        self.set_position_client.call_async(request).add_done_callback(self._on_edit_done)

    def _remove_position(self):
        label = self.label_var.get().strip() or self._selected_label()
        if not label:
            self.message_var.set('Select a position to remove')
            return
        self.remove_position_client.call_async(
            RemovePosition.Request(label=label)).add_done_callback(self._on_edit_done)

    def _on_edit_done(self, future):
        response = future.result()
        if response is None:
            self.message_var.set('No answer from the dispatcher')
        else:
            self.message_var.set(response.message)

    def _clear_form(self):
        for var in (self.label_var, self.x_var, self.y_var):
            var.set('')
        self.heading_var.set('0')
        self.position_tree.selection_remove(*self.position_tree.selection())

    def _selected_label(self):
        selection = self.position_tree.selection()
        return selection[0] if selection else ''


def _key(position):
    return (position.label, position.x, position.y, position.yaw)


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
