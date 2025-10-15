#include <math.h>


// ticks per cicle
int ticksForWorker(int num) {
  float scale = 0.4 * num;
  float noise = random(0, 100) / 100.0f; // 0..1
  SerialUSB.print("scale: ");SerialUSB.println(scale);
  return (int)(1000 + scale * (0.8f + 0.5f * noise)); // ~[0.8..1.3]*scale
}

// ideal correction function
float limits[4] = {15.0f, 40.0f,60.0f,80.0f};

#define calibration 0
#define skip 1
#define transition 2
#define correction 3
#define saturation 4

int zoneForScaledX(float x){
  for (int i=0; i<4;i++){
    if (x<=limits[i]) { return i;}
  }
  return 4;
}

#define correction_speed 0.1f
#define saturation_scale 50.0f // stimated to saturate correction load at a scale of 100 for load to be at 85% (limit on infinite is at 85, so actualy x=160 is closer.)
#define saturation_limit 80
#define interpolation_size  saturation_limit*2+1
float sigmoid(float scaled_ideal_x) {
  return 85.0 / (1.0 + expf(((-1.0)*correction_speed) * (scaled_ideal_x - (saturation_scale / 2.0))));
}
volatile float interpolation[interpolation_size]; // [i] in 0->saturation_limit*2 = sigmoide(i/2.0)

// Devuelve el i cuyo sigmoid(i) está más cerca de load
float closest_scaled_ideal_x(float load) {
  float target = load;
  float f0 = interpolation[0];

  // Si sigmoid(0.0) es mayor que load, devolver 0.0
  if (f0 > target) return 0.0;

  float best_i = 0.0;
  float best_diff = fabsf(f0 - target);

  for (int i = 1; i < interpolation_size; i++) {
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
  SerialUSB.begin(9600);
  while(!SerialUSB) { ; }
  for (int i=0;i<=saturation_limit*2;i++){
    interpolation[i] = sigmoid(i/2.0f);
  }
}

volatile int calibration_for_skip_iter = 0;
volatile bool calibrating = true;
volatile bool skipping = false;
volatile int iter = 0;
volatile bool correcting = true;

#define MAX_ITERS 200
volatile float iter_loads[MAX_ITERS];
volatile float iter_ideal_scaled_x[MAX_ITERS];
volatile float iter_errors[MAX_ITERS];
volatile float load_step = 10.0;   // puede variar dinámicamente
volatile float avgGain = 0.0;
volatile bool transition_zone_entered = false;

void loop() {
  SerialUSB.print("threadLoad[1-3]: ");
  for (int i = 1; i < 4; i++) {
    SerialUSB.print(threadLoad[i]);
    SerialUSB.print(" ");
  }
  SerialUSB.println();

  // Simulación de carga
  for (int i = 1; i < 4; i++) {
    loadTicks[i] = ticksForWorker(threadLoad[i]);
    SerialUSB.print("worker "); SerialUSB.print(i);
    SerialUSB.print(": "); SerialUSB.println(loadTicks[i]);
  }

  loadTicks[2] = loadTicks[2] * 1.5;
  loadTicks[4] = accum - (loadTicks[1] + loadTicks[2] + loadTicks[3]);

  // Cálculo de CPU_i
  for (int i = 1; i < 4; i++) {
    CPU_i[i] = 100.0 * loadTicks[i] / accum;
    SerialUSB.print("cpu "); SerialUSB.print(i);
    SerialUSB.print(": "); SerialUSB.println(CPU_i[i]);
  }

  CPU_i[4] = 100.0 - (CPU_i[1] + CPU_i[2] + CPU_i[3]);

  float load = CPU_i[1] + CPU_i[2] + CPU_i[3];

  float closer_x = closest_scaled_ideal_x(load);
  int index = closer_x * 2.0;
  float closer_load = interpolation[index];

  SerialUSB.print("iter: "); SerialUSB.println(iter);
  SerialUSB.print("worker input: "); SerialUSB.println(threadLoad[1]);
  SerialUSB.print("load: "); SerialUSB.println(load);
  SerialUSB.print("closer x: "); SerialUSB.println(closer_x);
  SerialUSB.print("closer load: "); SerialUSB.println(closer_load);

  if (calibrating) {
    if (closer_x>limits[1]) {
      calibrating = false;
      skipping = true;
      SerialUSB.println("expected to enter transition");SerialUSB.println();
    }
    if (!skipping){
      SerialUSB.print("calibrating iter: ");SerialUSB.println(calibration_for_skip_iter);
      float prev = threadLoad[1];
      for (int i = 1; i < 4; i++) {
        threadLoad[i] = prev*1.75;
      }
      calibration_for_skip_iter++;
    }
    
  } else {
    
    if (closer_x >= saturation_limit) { 
      SerialUSB.print("Reached closer_x > ");SerialUSB.print(saturation_limit);SerialUSB.println(", stopping correction.");
      correcting = false;
    }
    if (iter > MAX_ITERS) {
      SerialUSB.println("Reached MAX_ITERS, stopping correction.");
      correcting = false;
    }

    if (correcting && iter<=MAX_ITERS) {
      float error = fabsf(load - closer_load);
      // Guardar valores de la iteración
      iter_loads[iter] = load;
      iter_ideal_scaled_x[iter] = closer_x;
      iter_errors[iter] = error;
      iter++;


      if (iter > 1) {
        if (iter_errors[iter - 1] > error) {
          SerialUSB.print("error decreased: ");
        } else {
          SerialUSB.print("error increased: ");
        }
        SerialUSB.print(iter_errors[iter - 1]);
        SerialUSB.print(" current: ");
        SerialUSB.println(error);

        // Actualiza las cargas con el paso actual
        for (int i = 1; i < 4; i++) {
          threadLoad[i] += load_step;
          if (threadLoad[i] < 0) threadLoad[i] = 0;
        }
        SerialUSB.print("worker next load: ");
        SerialUSB.println(threadLoad[1]);
      }
      // ============================
      // AUTOAJUSTE DE LOAD_STEP (derivada sigmoide)
      // ============================
      if (iter > 2) {
        float dLoad = iter_loads[iter - 1] - iter_loads[iter - 2];
        float dX    = iter_ideal_scaled_x[iter - 1] - iter_ideal_scaled_x[iter - 2];
        if (fabsf(dX) < 1e-3f) dX = (dX >= 0 ? 1e-3f : -1e-3f);
        float Gobs  = dLoad / dX;           // pendiente observada

        // Pendiente deseada de la sigmoide en el punto actual:
        float Gdes  = correction_speed * closer_load * (1.0f - closer_load/85.0f);

        // Suaviza la ganancia observada para robustez al ruido
        float alpha = 0.2f;
        avgGain = (1 - alpha) * avgGain + alpha * Gobs;

        // Ratio de ritmos (deseado/observado)
        float eps = 1e-3f;
        float ratio;

        float transition_zone = limits[1];      // x donde la pendiente empezara a decrecer
        float saturation_zone = limits[2]; // comienza a frenar  a partir de 75% del x donde concidero sigmoid(>x)=85 del rango, en este caso 60.0

        // Fase de crecimiento
        if (!transition_zone_entered && closer_x < transition_zone) {
          ratio = fabsf(avgGain) / (Gdes + eps);     // crece rápido
        }
        // Zona de transición (mezcla lineal entre ambas)
        else if (closer_x < saturation_zone) {
          transition_zone_entered = true; // closer_x fluctuates, so this should be used as long as it has reached this zone at least once
          float w = (closer_x - transition_zone) / (saturation_zone - transition_zone);
          float ratio_grow = fabsf(avgGain) / (Gdes + eps);
          float ratio_brake = fabsf(Gdes) / (avgGain + eps);
          ratio = (1.0f - w) * ratio_grow + w * ratio_brake; // mezcla suave
        }
        // Fase de saturación (control fino)
        else {
          ratio = fabsf(Gdes) / (avgGain + eps);     // prioriza estabilidad
        }


        if (ratio > 1.05f) {
          float factor = 1.0f + 0.15f * (ratio - 1.0f);
          if (factor > 1.25f) factor = 1.25f;
          load_step *= factor;
        } else if (ratio < 0.9f) {
          load_step *= 0.75f;   // frena si se pasa demasiado
        }
        load_step = constrain(load_step, 50.0f, 400.0f);
        

        SerialUSB.print("Gobs: "); SerialUSB.print(Gobs);
        SerialUSB.print("  avgGain: "); SerialUSB.print(avgGain);
        SerialUSB.print("  Gdes: "); SerialUSB.print(Gdes);
        SerialUSB.print("  ratio: "); SerialUSB.print(ratio);
        SerialUSB.print("  load_step: "); SerialUSB.println(load_step);
      }

    }
  }


  delay(2000);
}
