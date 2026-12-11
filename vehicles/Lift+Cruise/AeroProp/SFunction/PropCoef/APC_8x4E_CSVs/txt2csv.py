import csv
import glob
import os
import re


def convert_txt_to_csv_builtin(folder_path="."):
    txt_files = glob.glob(os.path.join(folder_path, "*.txt"))

    for file_path in txt_files:
        csv_path = os.path.splitext(file_path)[0] + ".csv"

        with (
            open(file_path, "r") as infile,
            open(csv_path, "w", newline="") as outfile,
        ):
            writer = csv.writer(outfile)

            for line in infile:
                # Strip leading/trailing whitespace and split by multi-spaces
                row = re.split(r"\s+", line.strip())
                if row and row[0]:  # Skip empty lines
                    writer.writerow(row)

        print(f"Converted: {file_path} -> {csv_path}")


# Run conversion for current directory
convert_txt_to_csv_builtin()
