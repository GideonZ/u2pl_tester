#!/usr/bin/python3

import tkinter as tk
import logging
import traceback
import os
import sys
import git
from tkinter import ttk, messagebox, filedialog
import tkinter.scrolledtext as tkscrolled
from PIL import ImageTk, Image
from pprint import pprint
from tests import UltimateIIPlusLatticeTests, TestFail, TestFailCritical, JtagClientException
from support import TesterADC
from datetime import datetime
from db import Database
from decimal import *

# sudo apt install python3-pil python3-pil.imagetk

class TextboxLogHandler(logging.StreamHandler):
    def __init__(self, widget):
        logging.StreamHandler.__init__(self)
        self.widget = widget

    def emit(self, record):
        # Record has: name, msg, args, levelname, levelno, pathname, filename, module,
        # exc_info, exc_text,stack_info, lineno, funcName, created, msecs, relativeCreated,
        # thread, threadName, processName, process, message, asctime
        if self.formatter:
            text = self.formatter.format(record)
        else:
            text = record.message
        self.widget.insert(tk.END, text + '\n')
        self.widget.see(tk.END)
        self.widget.update()

class InfoField:
    def __init__(self, parent, name, col, row, label_width, info_width):
        self.frame = tk.Frame(parent)
        self.label = tk.Label(self.frame, text = name, padx = 10, pady = 2, width = label_width)
        self.label.grid(column = 0, row = 0, sticky=tk.W)
        self.entry = tk.Label(self.frame, borderwidth=2, relief="groove", width = info_width, anchor = 'w')
        self.entry.grid(column = 1, row = 0, pady = 2)
        self.frame.grid(column = col, row = row)
        self._info = ""

    @property
    def info(self):
        return self._info

    @info.setter
    def info(self, data):
        self._info = data
        self.entry.configure(text = data)
        self.frame.update()

class InfoFields:
    def __init__(self, parent, fields, col, row, label_width, info_width):
        #self.field_names = fields
        self.fields = { }
        self.frame = tk.Frame(parent, borderwidth=2, relief="ridge")
        for idx, field in enumerate(fields):
            self.fields[field] = InfoField(self.frame, field, 0, idx, label_width, info_width)
        self.frame.grid(column = col, row = row, padx = 8, pady = 8)

    def set(self, name, value):
        self.fields[name].info = value

    def clear(self):
        for stat in self.fields:
            self.fields[stat].info = ""

class ResultsTab:
    """Shows the test runs stored in the local data files (see db.py)."""
    # (field in tests.jsonl, column title, width)
    COLUMNS = [
        ('serial',    'Serial #',   90),
        ('date',      'Date',      150),
        ('result',    'Result',     60),
        ('failed',    'Failed',     90),
        ('board_rev', 'Rev',        40),
        ('fpga_id',   'FPGA ID',   140),
        ('supply',    'Supply',     60),
        ('bootcurr',  'Boot mA',    65),
        ('v50',       '5.0V',       55),
        ('v43',       '4.3V',       55),
        ('v33',       '3.3V',       55),
        ('v25',       '2.5V',       55),
        ('v18',       '1.8V',       55),
        ('v11',       '1.1V',       55),
        ('v09',       '0.9V',       55),
        ('refclk',    'Ref. Clock', 90),
        ('osc',       'Oscillator', 90),
        ('flashed',   'Flashed',    60),
        ('booted',    'Booted',     60),
        ('git',       'Git',        70),
    ]

    def __init__(self, parent, db):
        self.db = db
        self.rows = []
        self.sort_col = 'date'
        self.sort_reverse = True  # newest first

        self.frame = tk.Frame(parent)
        self.frame.columnconfigure(0, weight = 1)
        self.frame.rowconfigure(1, weight = 1)

        bar = tk.Frame(self.frame)
        bar.grid(column = 0, row = 0, columnspan = 2, sticky = tk.EW, padx = 8, pady = 6)
        tk.Label(bar, text = "Filter serial #:").pack(side = tk.LEFT)
        self.filter_var = tk.StringVar()
        self.filter_var.trace_add('write', lambda *args: self.populate())
        tk.Entry(bar, textvariable = self.filter_var, width = 15).pack(side = tk.LEFT, padx = 4)
        self.fail_only = tk.IntVar()
        tk.Checkbutton(bar, text = "Failures only", var = self.fail_only, command = self.populate).pack(side = tk.LEFT, padx = 8)
        tk.Button(bar, text = "Refresh", command = self.refresh).pack(side = tk.LEFT, padx = 4)
        tk.Button(bar, text = "Export CSV...", command = self.export).pack(side = tk.LEFT, padx = 4)
        self.summary = tk.Label(bar, text = "", anchor = 'e')
        self.summary.pack(side = tk.RIGHT)

        ids = [c[0] for c in self.COLUMNS]
        self.tree = ttk.Treeview(self.frame, columns = ids, show = 'headings', selectmode = 'browse')
        for (cid, title, width) in self.COLUMNS:
            self.tree.heading(cid, text = title, command = lambda c = cid: self.sort_by(c))
            self.tree.column(cid, width = width, minwidth = 30, stretch = False,
                             anchor = 'w' if cid in ('serial', 'date', 'failed', 'fpga_id', 'git') else 'e')
        self.tree.tag_configure('fail', background = '#ffd0d0')
        self.tree.tag_configure('pass', background = '#d8f5d8')
        vsb = ttk.Scrollbar(self.frame, orient = 'vertical', command = self.tree.yview)
        hsb = ttk.Scrollbar(self.frame, orient = 'horizontal', command = self.tree.xview)
        self.tree.configure(yscrollcommand = vsb.set, xscrollcommand = hsb.set)
        self.tree.grid(column = 0, row = 1, sticky = "nsew", padx = (8, 0))
        vsb.grid(column = 1, row = 1, sticky = tk.NS)
        hsb.grid(column = 0, row = 2, sticky = tk.EW, padx = (8, 0))
        self.tree.bind('<Double-1>', self.show_log)

        tk.Label(self.frame, text = f"Data folder: {db.data_dir}   (double-click a row to view its log)",
                 anchor = 'w').grid(column = 0, row = 3, sticky = tk.EW, padx = 8, pady = 4)

    @staticmethod
    def is_pass(row):
        return not row.get('critical') and not row.get('failed')

    def refresh(self):
        try:
            _fields, rows = self.db.test_rows()
        except Exception as e:
            messagebox.showerror("Results", f"Could not read test results:\n{e}")
            return
        for row in rows:
            row['result'] = 'PASS' if self.is_pass(row) else ('CRIT' if row.get('critical') else 'FAIL')
            if row.get('git'):
                row['git'] = str(row['git'])[:8]
        self.rows = rows
        self.populate()

    def populate(self):
        self.tree.delete(*self.tree.get_children())
        flt = self.filter_var.get().strip().lower()
        rows = [r for r in self.rows if flt in str(r.get('serial', '')).lower()]
        if self.fail_only.get():
            rows = [r for r in rows if not self.is_pass(r)]

        def key(r):
            v = r.get(self.sort_col, '')
            try:
                return (0, float(v), '')
            except (TypeError, ValueError):
                return (1, 0.0, str(v))
        rows.sort(key = key, reverse = self.sort_reverse)

        for idx, r in enumerate(rows):
            values = ['' if r.get(c[0]) is None else str(r.get(c[0])) for c in self.COLUMNS]
            self.tree.insert('', tk.END, iid = str(idx), values = values,
                             tags = ('pass' if self.is_pass(r) else 'fail',))
        self.shown = rows

        serials = {r.get('serial') for r in self.rows}
        passed = {r.get('serial') for r in self.rows if self.is_pass(r)}
        self.summary.configure(text = f"{len(rows)} of {len(self.rows)} runs shown   |   "
                                      f"{len(serials)} boards, {len(passed)} with a passing run")

    def sort_by(self, col):
        if self.sort_col == col:
            self.sort_reverse = not self.sort_reverse
        else:
            self.sort_col, self.sort_reverse = col, False
        self.populate()

    def show_log(self, event):
        sel = self.tree.focus()
        if not sel:
            return
        row = self.shown[int(sel)]
        log = self.db.find_log(row.get('serial'), row.get('date'))
        win = tk.Toplevel(self.frame)
        win.title(f"Log of {row.get('serial')} - {row.get('date')}")
        text = tkscrolled.ScrolledText(win, width = 100, height = 40, wrap = 'word')
        text.pack(fill = tk.BOTH, expand = True)
        text.insert(tk.END, log if log is not None else "No log found for this test run.")
        text.configure(state = 'disabled')

    def export(self):
        outdir = filedialog.askdirectory(title = "Export CSV to folder")
        if not outdir:
            return
        try:
            msg = self.db.export_csv(outdir)
            messagebox.showinfo("Export", msg)
        except Exception as e:
            messagebox.showerror("Export", f"Export failed:\n{e}")

class MyGui:
    def __init__(self):
        self.CollectTests()
        self.db = Database()
        repo = git.Repo(search_parent_directories=True)
        self.gitsha = repo.head.object.hexsha

    def CollectTests(self):
        self.testsuite = UltimateIIPlusLatticeTests()
        self.after = { }
        functions = self.testsuite.get_all_tests()
        self.functions = { }
        for (name, func) in functions.items():
            if func.__doc__:
                self.functions[name] = (func, func.__doc__)
            else:
                self.functions[name] = (func, name[9:])

        self.after['test_001_regulators'] = self.UpdateVoltages
        self.after['test_000_boot_current'] = self.UpdateCurrent
        self.after['test_019_unique_id'] = self.UpdateUniqueId
        self.after['test_018_frequencies'] = self.UpdateOscillator
        self.after['test_020_board_revision'] = self.UpdateBoardRevision

    def FlashUpdateFPGA(self, val):
        self.progress[0]['value'] = val
        self.progress[0].update()

    def FlashUpdateAppl(self, val):
        self.progress[1]['value'] = val
        self.progress[1].update()

    def FlashUpdateFAT(self, val):
        self.progress[2]['value'] = val
        self.progress[2].update()

    def StartButtonClick(self, param):
        # A <Button-1> binding also fires on a disabled button; don't start while a test is running
        if str(self.start_button['state']) != 'normal':
            return
        self.window.after(10, self.ExecuteTests)

    def SerialEnterPressed(self, event):
        if self.serial_entry.get().strip():
            self.StartButtonClick(event)

    def RunOneTest(self, name):
        (func, doc) = self.functions[name]
        self.textbox.insert(tk.END, f"Running test '{doc}'\n{'-' * (14 + len(doc))}\n")
        self.textbox.see(tk.END)
        self.window.update()
        critical = False
        try:
            func(self.testsuite)
            self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_pass)
            self.textbox.insert(tk.END, "-> Result: OK!\n\n")
        except TestFailCritical as e:
            self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_fail)
            self.textbox.insert(tk.END, "-> Result: CRITICAL FAILURE!\n")
            self.textbox.insert(tk.END, f"Reason: {e}\n\n")
            critical = True
            self.errors += 1
            self.critical = True
        except TestFail as e:
            self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_fail)
            self.textbox.insert(tk.END, "-> Result: FAIL!\n")
            self.textbox.insert(tk.END, f"Reason: {e}\n\n")
            self.failed_tests.append(name[5:8]) # Add number to list
            self.errors += 1
        except JtagClientException as e:
            messagebox.showerror("Failure!", f"Communication Error!\n{e}\nRestart Tester Application!")
            exit()

        if name in self.after:
            try:
                self.after[name]()
            except TestFailCritical as e:
                self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_fail)
                self.textbox.insert(tk.END, "-> Result: CRITICAL FAILURE!\n")
                self.textbox.insert(tk.END, f"Reason: {e}\n\n")
                critical = True
                self.errors += 1
                self.critical = True

        self.textbox.see(tk.END)
        self.window.update()
        return critical

    def ExecuteTests(self):
        self.start_button.configure(state = 'disabled')
        self.progress[0]['value'] = 0
        self.progress[1]['value'] = 0
        self.progress[2]['value'] = 0
        self.textbox.delete(1.0, tk.END)
        self.window.update()

        self.serial = self.serial_entry.get()
        if len(self.serial) == 0:
            messagebox.showerror("Serial #", "No serial number given!")
            self.start_button.configure(state = 'normal')
            self.serial_entry.focus_force()
            return

        if not hasattr(self.testsuite, 'dut'):
            try:
                self.testsuite.startup()
            except Exception as e:  # JtagClientException, but also e.g. pyftdi UsbToolsError when the tester is not found
                messagebox.showerror("Failure!", f"Could not communicate with tester.\n{e}\nCheck if it is powered.\nCheck the USB connection.")
                self.start_button.configure(state = 'normal')
                self.serial_entry.focus_force()
                return

        self.errors = 0
        self.flashed = "No"
        self.boot_ok = False
        self.critical = False
        self.failed_tests = [ ]
        self.testsuite.reset_variables()

        for name, _ in self.functions.items():
            self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_err)

        self.stats.clear()
        self.stats.set('Serial #', self.serial)
        self.serial_entry.delete(0, tk.END)
        self.window.update()

        for name in self.functions:
            if "test" in name:
                if True: #not self.test_skip[name].get():
                    if self.RunOneTest(name): # Returns 'true' when a critical error occurred (could also have re-raised)
                        break

        # If all tests are successful, the board can be flashed
        if self.errors == 0:
            if not self.flash_tester.get():
                self.testsuite.program_flash([self.FlashUpdateFPGA, self.FlashUpdateAppl, self.FlashUpdateFAT])
                self.flashed = "Yes"
            else:
                self.testsuite.program_tester(self.FlashUpdateFPGA)
                self.flashed = "SlotTester"

            if not self.flash_tester.get():
                self.boot_ok = self.testsuite.late_099_boot()
                self.testsuite.dut_off()            
                if not self.boot_ok:
                    self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_fail)
                    self.textbox.insert(tk.END, "\n!!! BOARD DOESN'T BOOT !!!\n\n")
                    messagebox.showerror("Reject", "Board doesn't boot correctly after Flashing.")
                else:
                    self.test_icon_canvases[name].itemconfig(self.test_icon_images[name], image = self.img_pass)
                    self.textbox.insert(tk.END, "\n*** BOARD SUCCESSFULLY TESTED AND PROGRAMMED! ***\n\n")
            else:
                self.textbox.insert(tk.END, "\n*********************************************\n")
                self.textbox.insert(tk.END, "\n*** BOARD TESTED AS U64II FACTORY TESTER! ***\n")
                self.textbox.insert(tk.END, "\n*********************************************\n\n")

        else:
            self.testsuite.dut_off()            
            messagebox.showerror("Reject", "Board has not been programmed due to errors.")

        self.testsuite.dut_off()            
        self.textbox.see(tk.END)
        self.window.update()
        self.testsuite.shutdown()
        try:
            self.write_test_to_db()
        except Exception as e:
            messagebox.showerror("Database", f"Could not save test results!\n{e}")
        self.start_button.configure(state = 'normal')
        self.serial_entry.focus_force()

    def setup(self):
        self.window=tk.Tk()
        self.window.report_callback_exception = self.ReportCallbackException
        self.window.title('Ultimate-II+L Factory Tester')
        self.img_logo = ImageTk.PhotoImage(Image.open("logo.jpg"))
        self.img_pass = ImageTk.PhotoImage(Image.open("pass.png"))
        self.img_fail = ImageTk.PhotoImage(Image.open("fail.png"))
        self.img_err  = ImageTk.PhotoImage(Image.open("err.png"))
        self.window.wm_iconphoto(False, self.img_pass)

        self.window.rowconfigure(0, weight = 1)
        self.window.columnconfigure(0, weight = 1)
        self.notebook = ttk.Notebook(self.window)
        self.notebook.grid(column = 0, row = 0, sticky = "nsew")
        self.main = tk.Frame(self.notebook)
        self.notebook.add(self.main, text = "  Tester  ")
        self.results = ResultsTab(self.notebook, self.db)
        self.notebook.add(self.results.frame, text = "  Results  ")
        self.notebook.bind('<<NotebookTabChanged>>', self.TabChanged)

        self.main.columnconfigure(0, weight = 2)
        self.main.columnconfigure(1, weight = 1)
        self.main.columnconfigure(2, weight = 1)
        self.main.columnconfigure(3, weight = 1)
        self.logo_canvas = tk.Canvas(self.main, width = self.img_logo.width(), height = self.img_logo.height())
        self.logo_canvas.create_image(self.img_logo.width() // 2, self.img_logo.height() // 2, image = self.img_logo)
        self.logo_canvas.grid(column = 0, row = 0, columnspan=4)

        self.test_frames = [ tk.Frame(self.main, padx = 5, pady = 5), tk.Frame(self.main, padx = 5, pady = 5) ]
        num_tests = len(self.functions)
        per_frame = (num_tests + 1) // 2
        self.test_icon_canvases = { }
        self.test_icon_images = { }
        self.test_skip = { }
        for idx, name in enumerate(self.functions):
            (_func, doc) = self.functions[name]
            test_frame = self.test_frames[idx // per_frame]
            #tk.Label(test_frame, text = doc, font=("Liberation Serif", 15)).grid(column = 0, row = len(self.test_icon_canvases), sticky=tk.W)
            canvas = tk.Canvas(test_frame, width = 48, height = 48)
            canvas.grid(column = 1, row = len(self.test_icon_canvases))
            #self.test_skip[name] = tk.IntVar()
            #tk.Checkbutton(test_frame, text = doc, var = self.test_skip[name], font=("Liberation Serif", 15)).grid(
            #    column = 0, row = len(self.test_icon_canvases), sticky=tk.W)
            tk.Label(test_frame, text = doc, font=("Liberation Serif", 15)).grid(
                column = 0, row = len(self.test_icon_canvases), sticky=tk.W)
            self.test_icon_canvases[name] = canvas
            self.test_icon_images[name] = canvas.create_image(24, 24)

        self.test_frames[0].grid(column = 2, row = 1)
        self.test_frames[1].grid(column = 3, row = 1)

        #pprint(self.test_skip)
        self.serial_frame = tk.Frame(self.main)
        tk.Label(self.serial_frame, text = "Serial #:").grid(column = 0, row = 0)
        self.serial_entry = tk.Entry(self.serial_frame)
        self.serial_entry.grid(column = 1, row = 0)
        self.serial_entry.bind('<Return>', self.SerialEnterPressed)
        self.serial_entry.bind('<KP_Enter>', self.SerialEnterPressed)
        self.serial_frame.grid(column = 1, row = 3)

        self.start_button = tk.Button(self.main, text="Start!", font=("Liberation Serif", 16))
        self.start_button.grid(columnspan = 2, column = 2, row = 3, sticky = tk.EW, padx = 15, pady = 15)
        self.start_button.bind('<Button-1>', self.StartButtonClick)

        self.textbox = tkscrolled.ScrolledText(self.main, width = 80, height = 20, wrap='word')
        self.textbox.grid(column = 0, row = 1, padx = 8, pady = 8, sticky="nsew", rowspan = 3)

        self.progress_frame = tk.Frame(self.main)
        self.progress = []
        self.progress.append(ttk.Progressbar(self.progress_frame, orient = 'horizontal', mode = 'determinate', length = 500))
        self.progress.append(ttk.Progressbar(self.progress_frame, orient = 'horizontal', mode = 'determinate', length = 500))
        self.progress.append(ttk.Progressbar(self.progress_frame, orient = 'horizontal', mode = 'determinate', length = 500))
        self.progress[0].grid(column = 1, row = 0, pady = 4)
        self.progress[1].grid(column = 1, row = 1, pady = 4)
        self.progress[2].grid(column = 1, row = 2, pady = 4)
        self.flash_tester = tk.IntVar()
        tk.Checkbutton(self.main, text = "Flash U64 Cart Tester", var = self.flash_tester).grid(column = 1, row = 2, sticky=tk.W)
        tk.Label(self.progress_frame, text = "Flashing FPGA Bitfile", anchor = 'w').grid(column = 0, row = 0, sticky = tk.W, padx = 10)
        tk.Label(self.progress_frame, text = "Flashing Application", anchor = 'w').grid(column = 0, row = 1, sticky = tk.W, padx = 10)
        tk.Label(self.progress_frame, text = "Flashing FAT FileSystem", anchor = 'w').grid(column = 0, row = 2, sticky = tk.W, padx = 10)
        self.progress_frame.grid(columnspan = 3, column = 1, row = 2, padx = 10, pady = 5)

        self.stats = InfoFields(self.main, ["Serial #", "Tester Supply", "Boot Current", "+5.0V", "+4.3V", "+3.3V", "+2.5V", "+1.8V",
                                              "+1.1V", "+0.9V", "Flash ID",
                                              "FPGA ID", "Lot #", "Wafer #", "X / Y / Step",
                                              "Ref. Clock", "Oscillator", "Board Revision"], 1, 1, 14, 20)

        ch = TextboxLogHandler(self.textbox)
        ch.setFormatter(logging.Formatter('%(asctime)s - %(name)s - %(message)s'))
        UltimateIIPlusLatticeTests.add_log_handler(ch)
        TesterADC.add_log_handler(ch)

        messagebox.showinfo("Welcome!", "Welcome to the U2+L Tester.\nPlace a board and press start!\n")

        self.textbox.insert(tk.END, "Welcome to the U2+L Tester.\nPlace a board and press start!\n")
        self.textbox.see(tk.END)
        self.window.update()
        self.serial_entry.focus_force()

    def run(self):
        self.window.mainloop()

    def ReportCallbackException(self, exc_type, exc_value, exc_tb):
        """Called by Tk for any uncaught exception in a callback; show it instead of failing silently."""
        tb_text = ''.join(traceback.format_exception(exc_type, exc_value, exc_tb))
        print(tb_text, file = sys.stderr)
        try:
            self.textbox.insert(tk.END, f"\n!!! UNEXPECTED ERROR !!!\n{tb_text}\n")
            self.textbox.see(tk.END)
        except Exception:
            pass
        # Try to leave the hardware in a safe state; ignore failures (tester may not be reachable)
        try:
            if hasattr(self.testsuite, 'dut'):
                self.testsuite.dut_off()
        except Exception:
            pass
        try:
            self.start_button.configure(state = 'normal')
        except Exception:
            pass
        last = traceback.extract_tb(exc_tb)[-1] if exc_tb else None
        where = f"\n\nLocation: {os.path.basename(last.filename)}:{last.lineno} in {last.name}()" if last else ""
        messagebox.showerror("Unexpected Error",
                             f"{exc_type.__name__}: {exc_value}{where}\n\n"
                             "The board was NOT completely tested. The full traceback is shown in the log window.")
        try:
            self.serial_entry.focus_force()
        except Exception:
            pass

    def TabChanged(self, event):
        if self.notebook.select() == str(self.results.frame):
            self.results.refresh()

    def UpdateCurrent(self):
        self.stats.set('Tester Supply', f'{self.testsuite.supply:.2f} V')
        self.stats.set('Boot Current', f'{self.testsuite.current:.0f} mA')

    def UpdateVoltages(self):
        self.stats.set('+5.0V', self.testsuite.voltages[0])
        self.stats.set('+4.3V', self.testsuite.voltages[1])
        self.stats.set('+3.3V', self.testsuite.voltages[2])
        self.stats.set('+2.5V', self.testsuite.voltages[3])
        self.stats.set('+1.8V', self.testsuite.voltages[4])
        self.stats.set('+1.1V', self.testsuite.voltages[5])
        self.stats.set('+0.9V', self.testsuite.voltages[6])

    def UpdateOscillator(self):
        self.stats.set('Ref. Clock', f'{self.testsuite.refclk:.6f} MHz')
        self.stats.set('Oscillator', f'{self.testsuite.osc:.6f} MHz')
        
    def UpdateUniqueId(self):
        fpga_id_string = f'{self.testsuite.unique:016X}'
        self.stats.set('FPGA ID', fpga_id_string)
        self.stats.set('Lot #', f'{self.testsuite.lot:08X}')
        self.stats.set('Wafer #', f'{self.testsuite.wafer}')
        self.stats.set('X / Y / Step', f'({self.testsuite.x_pos}, {self.testsuite.y_pos}, {self.testsuite.extra})')
        #board = self.db.get_board(self.serial)
        #if board:
        #    if 'fpga_id' in board:
        #        if board['fpga_id'] != fpga_id_string:
        #            msg = f"Serial Number {self.serial} has already been used for a board with FPGA ID {board['fpga_id']}!"
        #            messagebox.showerror("Wrong Serial #", msg)
        #            raise TestFailCritical(msg)

    def UpdateBoardRevision(self):
        self.stats.set('Board Revision', f'{self.testsuite.revision}')
        self.stats.set('Flash ID', f'{self.testsuite.flashid:016X}')
        if self.testsuite.revision == 16:
            self.testsuite.proto = True
            self.errors -= 1
            # Rerun test!
            self.RunOneTest('test_001_regulators')

    def write_test_to_db(self):
        # Write board to board table
        if self.testsuite.unique != 0 and self.testsuite.flashid != 0:
            self.db.add_board({
                'serial': self.serial,
                'fpga_id': f'{self.testsuite.unique:016X}',
                'flash_id': f'{self.testsuite.flashid:016X}',
                'board_rev': self.testsuite.revision,
            })

        time = datetime.now().strftime("%Y-%m-%d, %H:%M:%S")

        # Write statistiscs to stats table
        self.db.add_test_results({
            'serial': self.serial,
            'date': time,
            'supply': Decimal(f'{self.testsuite.supply:.2f}'),
            'bootcurr': Decimal(f'{self.testsuite.current:.1f}'),
            'v50': self.testsuite.voltages[0][:-2],
            'v43': self.testsuite.voltages[1][:-2],
            'v33': self.testsuite.voltages[2][:-2],
            'v25': self.testsuite.voltages[3][:-2],
            'v18': self.testsuite.voltages[4][:-2],
            'v11': self.testsuite.voltages[5][:-2],
            'v09': self.testsuite.voltages[6][:-2],
            'refclk': Decimal(f'{self.testsuite.refclk:.6f}'),
            'osc': Decimal(f'{self.testsuite.osc:.6f}'),
            'git': self.gitsha,
            'flashed': self.flashed,
            'booted' : self.boot_ok,
            'critical': self.critical,
            'failed': ','.join(self.failed_tests),
            'flash_id': f'{self.testsuite.flashid:016X}',
        })

        self.db.add_log({'serial' : self.serial,
                         'date': time,
                         'log': self.textbox.get("1.0", tk.END) })

if __name__ == '__main__':
    gui = MyGui()
    gui.setup()
    gui.run()
