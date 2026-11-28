import pandas as pd
from jinja2 import Environment, FileSystemLoader

def create_struct_repr(df: pd.DataFrame, column_list: list[str] | None = None):
    if column_list is None: column_list = df.columns.tolist()

    for row in df.itertuples():
        print(f"{{{', '.join([f'.{name} = {getattr(row, name)}f' for name in column_list])}}},")

if __name__ == "__main__":
    import sys
    df = pd.read_csv(sys.argv[1])
    print()
    create_struct_repr(df, column_list=['cumVelocity_mps', 'Kp', 'Ki', 'Kd'])
