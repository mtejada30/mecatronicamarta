set xlabel "x-units" font "Times-Roman,16"
set ylabel "x-units" font "Times-Roman,16"
set title "x-units" font "Times-Roman,16"
set datafile separator ","
set key autotitle columnheader
set title "Fitness"
show title 
set xlabel "Iterations"
show xlabel
set ylabel "Fitness value"
show ylabel

# Plot from column a to column b
#plot for [col=21:21:1] '/Users/estherlunacolombini/Desktop/marta/martagenetic_05_11_23/bin/genome.csv' using 0:col with linespoints pt col dashtype col

plot '/home/marta2/Downloads/martagenetic/bin/genome.csv' using (column("savg")) with linespoints pt 10
pause -1
