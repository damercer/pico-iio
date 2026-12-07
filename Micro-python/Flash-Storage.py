import os

stat = os.statvfs("/")
block_size = stat[0]
total_blocks = stat[2]
free_blocks = stat[3]

total_fs = total_blocks * block_size
free_fs = free_blocks * block_size
used_fs = total_fs - free_fs

print(f"Filesystem Total: {total_fs} bytes ({total_fs / 1024 / 1024:.2f} MB)")
print(f"Filesystem Free:  {free_fs} bytes ({free_fs / 1024 / 1024:.2f} MB)")
print(f"Filesystem Used:  {used_fs} bytes")

