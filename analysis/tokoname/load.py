"""Reads the Tokoname field data (ten xlsx workbooks, one per segment; file names as in the code below)."""
import glob, os, datetime as dt
import numpy as np, pandas as pd
HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'data_gu_20260925')
COLS = ['wp', 't', 'd_gnss', 'd_ndt', 'diff', 'steer_cmd', 'steer_act']

def load(i):
    import openpyxl
    wb = openpyxl.load_workbook(os.path.join(DATA, f'データ{i}.xlsx'), read_only=True, data_only=True)
    rows = list(wb.worksheets[0].iter_rows(values_only=True))[1:]
    df = pd.DataFrame([r[:7] for r in rows if r[1] is not None], columns=COLS)
    t0 = df.t.iloc[0]
    sec = [(dt.datetime.combine(dt.date(2022,1,1), x) - dt.datetime.combine(dt.date(2022,1,1), t0)).total_seconds() for x in df.t]
    df['s'] = np.array(sec)
    df['clock'] = df.t
    return df

def load_all():
    return {i: load(i) for i in range(1, 11)}
