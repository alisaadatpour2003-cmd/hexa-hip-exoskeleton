#!/bin/bash

user_folder="$1"

# If folder doesn't exist or has less than 2 CSVs, exit
shopt -s nullglob
files=("$user_folder"/*.csv)
if [ ${#files[@]} -lt 2 ]; then
    echo "Not enough CSV files in $user_folder"
    exit 0
fi

# Sort by modification time, newest first
mapfile -t latest_two < <(ls -t -- "$user_folder"/*.csv | head -n 2)

file1="${latest_two[1]}"  # Older
file2="${latest_two[0]}"  # Newest

echo "file1 is $file1"
echo "file2 is $file2"

# Extract datetime from filename (Userid_username_YYYY-MM-DD HH:MM:SS.csv)
extract_time() {
    basename "$1" .csv | awk -F_ '{print $3" "$4}'   # $3 = date, $4 = time
}

t1=$(extract_time "$file1")
t2=$(extract_time "$file2")

echo "t1 is $t1"
echo "t2 is $t2"

# Convert to epoch seconds
epoch1=$(date -d "$t1" +%s)
epoch2=$(date -d "$t2" +%s)

echo "epoch1 is $epoch1"
echo "epoch2 is $epoch2"

# Calculate absolute difference in hours
diff_hours=$(( (epoch2 - epoch1) / 3600 ))
if (( diff_hours < 0 )); then
    diff_hours=$(( -diff_hours ))
fi

# Append if under 5 hours
if (( diff_hours < 5 )); then
    # Remove last line from both files into temp
    tmp1=$(mktemp)
    tmp2=$(mktemp)

    head -n -1 "$file1" > "$tmp1"
    head -n -1 "$file2" > "$tmp2"

    # Rebuild file1 (keep its header, add its cleaned rows, then file2 rows without header)
    head -n 1 "$tmp1" > "$file1"
    tail -n +2 "$tmp1" >> "$file1"
    tail -n +2 "$tmp2" >> "$file1"

    rm -f "$tmp1" "$tmp2" "$file2"
    echo "Merged $file2 into $file1 (last rows removed)"
else
    echo "Time difference >= 5h, not merging"
fi
