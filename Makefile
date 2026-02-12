bme280:	bme280.o compensation.o
	gcc -Wall $^ -o $@ -li2c -lm

%.o:	%.c %.h
	gcc -Wall -O2 -c $< -o $@ -lm

clean:
	rm -f *.o bme280
