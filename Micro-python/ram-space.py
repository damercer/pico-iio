import gc

# Run garbage collection first for an accurate reading
gc.collect()

free_ram = gc.mem_free()
used_ram = gc.mem_alloc()
total_ram = free_ram + used_ram

print(f"Free RAM: {free_ram} bytes")
print(f"Used RAM: {used_ram} bytes")
print(f"Total Heap RAM: {total_ram} bytes")
