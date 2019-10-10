CFLAGS = -I./remoteApi -I./include -DNON_MATLAB_PARSING \
-DMAX_EXT_API_CONNECTIONS=255 -m64 -D_GLIBCXX_USE_CXX11_ABI=0 -g
CPPFLAGS = -std=c++11

OS = $(shell uname -s)
ifeq ($(OS), Linux)
    CPPFLAGS += -D__linux
else
    CPPFLAGS += -D__APPLE__ -stdlib=libc++
endif

all:
	g++ $(CFLAGS) $(CPPFLAGS) -c Marta.cpp -o Marta.o
	g++ $(CFLAGS) $(CPPFLAGS) -c VRepClass.cpp -o VRepClass.o
	g++ $(CFLAGS) $(CPPFLAGS) -c shape.cpp -o shape.o
	g++ $(CFLAGS) $(CPPFLAGS) -c joint.cpp -o joint.o
	g++ $(CFLAGS) $(CPPFLAGS) -c jointPair.cpp -o jointPair.o
	g++ $(CFLAGS) $(CPPFLAGS) -c robot.cpp -o robot.o
	g++ $(CFLAGS) $(CPPFLAGS) -c main.cpp -o main.o -lm -L. -lga
	g++ $(CFLAGS) $(CPPFLAGS) -c test.cpp -o test.o -lm -L. -lga
	gcc $(CFLAGS) -c ./remoteApi/extApi.c -o extApi.o
	gcc $(CFLAGS) -c ./remoteApi/extApiPlatform.c -o extApiPlatform.o
	@mkdir -p bin
	g++ Marta.o extApi.o extApiPlatform.o VRepClass.o shape.o joint.o jointPair.o robot.o main.o -o bin/main -lpthread -lga -lm
	g++ Marta.o extApi.o extApiPlatform.o VRepClass.o shape.o joint.o jointPair.o robot.o test.o -o bin/test -lpthread -lga -lm

clean:
	@rm -f bin/*
	@rm -f *.o
