#include <math.h>

// ticks per cicle
int ticksForWorker(int num) {
  float min = num * 0.8;
  float max = num * 1.2;
  float scale = max - min;
  SerialUSB.print("scale: ");SerialUSB.println(scale);
  int result =  1000 + scale * (10.0 * (1+random(-50,50)/100.0)) ;
  return result;
}

// ideal correction function
float correction_speed = 0.01; 
float saturation_scale = 100.0; // stimated to saturate correction load at a scale of 100 for load to be at 85% (limit on infinite is at 85, so actualy x=110 is closer.)
int saturation_limit = 110;
float sigmoid(float scaled_ideal_x) {
  return 85.0 / (1.0 + expf(((-1.0)*correction_speed) * (scaled_ideal_x - (saturation_scale / 2.0))));
}
volatile float interpolation[221]; // [i] in 0->saturation_limit*2 = sigmoide(i/2.0)

// Devuelve el i cuyo sigmoid(i) está más cerca de load
float closest_scaled_ideal_x(float load) {
  float target = load;
  float f0 = interpolation[0];

  // Si sigmoid(0.0) es mayor que load, devolver 0.0
  if (f0 > target) return 0.0;

  float best_i = 0.0;
  float best_diff = fabsf(f0 - target);

  for (int i = 1; i < saturation_limit*2; i++) {
    float fi = interpolation[i];
    float diff = fabsf(fi - target);
    if (diff < best_diff) {
      best_diff = diff;
      best_i = i/2.0f;
    } else {
      break;
    }
  }

  return best_i;
}

#define USE_DOUBLE    FALSE   // Change to TRUE to use double precision (heavier)

#define CYCLE_MS      1000
#define NUM_THREADS   5  // Three working threads + loadEstimator (top) + 
                         // loop (as the idle thread)
                         // TOP thread is thread with id 0

char thread_name[NUM_THREADS][15] = { "top", 
                                       "worker_1", "worker_2", "worker_3",
                                       "idle" };

volatile int threadLoad[NUM_THREADS] = {0, 50, 50, 50, 0};

// new
volatile float CPU_i[NUM_THREADS] = {0.0, 0.0, 0.0, 0.0, 0.0};
volatile uint32_t loadTicks[NUM_THREADS] = {0,0,0,0,0};
int accum = 10000;


void setup(){
  SerialUSB.begin(115200);
  for (int i=0;i<221;i++){
    interpolation[i] = sigmoid(i/2.0f);
  }
}


volatile int iter = 0;
volatile bool correcting = true;

#define MAX_ITERS 200
volatile float iter_loads[MAX_ITERS];
volatile float iter_ideal_scaled_x[MAX_ITERS];
volatile float iter_errors[MAX_ITERS];
volatile int load_step = 10;


void loop(){
  SerialUSB.print("threadLoad[1-3]: ");
  for (int i = 1; i < 4; i++) {
    SerialUSB.print(threadLoad[i]);
    SerialUSB.print(" ");
  }
  SerialUSB.println();
  for (int i=1;i<4;i++){
    loadTicks[i] = ticksForWorker(threadLoad[i]);
    SerialUSB.print("woker ");SerialUSB.print(i);SerialUSB.print(": ");SerialUSB.println(loadTicks[i]);
  }
  loadTicks[2] = loadTicks[2]*1.5;
  
  loadTicks[4] = 10000 - (loadTicks[1]+loadTicks[2]+loadTicks[3]);

  for (int i=1; i<4; i++){
    CPU_i[i] = 100.0 * loadTicks[i]/accum;
    SerialUSB.print("cpu ");SerialUSB.print(i);SerialUSB.print(":");SerialUSB.println(CPU_i[i]);
  }

  CPU_i[4] = 100.0 - (CPU_i[1]+CPU_i[2]+CPU_i[3]);

  float load = CPU_i[1] + CPU_i[2] + CPU_i[3];

  float closer_x = closest_scaled_ideal_x(load);
  int index = closer_x * 2.0;
  float closer_load = interpolation[index];

  SerialUSB.print("iter: ");SerialUSB.println(iter);
  SerialUSB.print("worker input: ");SerialUSB.println(threadLoad[1]);
  SerialUSB.print("load: ");SerialUSB.println(load);
  SerialUSB.print("closer x: ");SerialUSB.println(closer_x);
  SerialUSB.print("closer load: ");SerialUSB.println(closer_load);
  if (closer_x > 100.0) {correcting = false;}
  if (correcting ){
    float error = fabsf(load - closer_load);
    float k = 1.5; // ganancia de ajuste

    if (iter > 1){
      if (iter_errors[iter-1] > error) {
        SerialUSB.print("error decreased: ");SerialUSB.print(iter_errors[iter-1]);SerialUSB.print(" current:");SerialUSB.println(error);
      } else {
        SerialUSB.print("error increased: ");SerialUSB.print(iter_errors[iter-1]);SerialUSB.print(" current:");SerialUSB.println(error);
      }


      // Distribuir la corrección entre los tres workers
      for (int i = 1; i < 4; i++) {
        //float step = k * error;
        //SerialUSB.print("step: ");SerialUSB.println(step);
        threadLoad[i] += load_step;
        if (threadLoad[i] < 0) threadLoad[i] = 0;
      }
      SerialUSB.print("worker next load: ");SerialUSB.println(threadLoad[1]);
    } 
    
    iter_loads[iter] = load;
    iter_ideal_scaled_x[iter] = closer_x;
    iter_errors[iter] = error;
    iter++;
    
  }

  delay(2000);
}