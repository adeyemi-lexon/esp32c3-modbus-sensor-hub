SRC = host_test.c ../main/modbus_rtu.c ../main/registers.c ../main/flow.c \
      ../main/onewire_ds18b20.c ../main/ads1115.c
host_test: $(SRC)
	$(CC) -std=c11 -Wall -Wextra -Werror -O2 -o $@ $(SRC)
	./host_test
.PHONY: host_test
