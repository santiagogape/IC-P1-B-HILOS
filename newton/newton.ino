#include <math.h>

// --- Interpolación de Newton en Arduino ---
// Filtra datos únicos y calcula los coeficientes del polinomio
volatile float TABLE[15][15];
const int N_SKIP = 5;
const int N_CAL  = 6;

// Datos originales
float input_skiped[N_SKIP] = {50.00, 75.00, 112.00, 168.00, 0.00};
float load_skiped[N_SKIP]  = {18.30, 29.20, 44.27, 66.47, 0.00};

float input_cal[N_CAL] = {168.00, 168.00, 168.00, 178.00, 188.00, 208.00};
float load_cal[N_CAL]  = {66.47, 66.47, 66.47, 70.56, 74.82, 82.74};

// --- Almacenamiento de puntos únicos ---
float input_all[N_SKIP + N_CAL];
float load_all[N_SKIP + N_CAL];
int n_valid = 0;

// --- Función para agregar pares únicos ---
void addUnique(float x, float y) {
  // Evita duplicados exactos
  for (int i = 0; i < n_valid; i++) {
    if (fabs(input_all[i] - x) < 0.0001 && fabs(load_all[i] - y) < 0.0001) return;
  }
  input_all[n_valid] = x;
  load_all[n_valid]  = y;
  n_valid++;
}

// --- Construcción de tabla de diferencias divididas de Newton ---
void newtonDifferences(float x[], float y[], int n) {
  // Inicializa primera columna con y[]
  for (int i = 0; i < n; i++) {
    TABLE[i][0] = y[i];
  }

  // Calcula diferencias divididas
  for (int j = 1; j < n; j++) {
    for (int i = 0; i < n - j; i++) {
      TABLE[i][j] = (TABLE[i+1][j-1] - TABLE[i][j-1]) / (x[i+j] - x[i]);
    }
  }
}


// ====== Imprimir polinomio ======
void printNewtonPolynomial() {
  SerialUSB.println("\nPolinomio de Newton:");
  SerialUSB.print("P(x) = ");
  for (int i = 0; i < n_valid; i++) {
    // coeficiente
    if (i > 0 && TABLE[0][i] >= 0) SerialUSB.print("+");
    SerialUSB.print(TABLE[0][i], 6);

    // producto (x - xj)
    for (int j = 0; j < i; j++) {
      SerialUSB.print("*(x - ");
      Serial.print(input_all[j], 6);
      SerialUSB.print(")");
    }

    if (i < n_valid-1) SerialUSB.print(" ");
  }
  SerialUSB.println();
}

float evalInput(float x){
  return newtonEval(input_all, n_valid, x);
}

// --- Evalúa el polinomio en un punto usando las diferencias ---
float newtonEval(float x[], int n, float xp) {
  float result = TABLE[0][0];
  float term = 1.0;
  for (int i = 1; i < n; i++) {
    term *= (xp - x[i-1]);
    result += term * TABLE[0][i];
  }
  return result;
}

void setup() {
  SerialUSB.begin(9600);
  while (!SerialUSB){;}
  // Combinar datos y filtrar válidos
  for (int i = 0; i < N_SKIP; i++) {
    if (input_skiped[i] != 0.0)
      addUnique(input_skiped[i], load_skiped[i]);
  }
  for (int i = 0; i < N_CAL; i++) {
    if (input_cal[i] != 0.0) {}
      //addUnique(input_cal[i], load_cal[i]);
  }

  SerialUSB.println("Pares únicos (input, load):");
  for (int i = 0; i < n_valid; i++) {
    SerialUSB.print(input_all[i]); SerialUSB.print(" , ");
    SerialUSB.println(load_all[i]);
  }

  // Ordenar por input (burbuja simple)
  for (int i = 0; i < n_valid-1; i++) {
    for (int j = 0; j < n_valid-1-i; j++) {
      if (input_all[j] > input_all[j+1]) {
        float tmpx = input_all[j]; input_all[j] = input_all[j+1]; input_all[j+1] = tmpx;
        float tmpy = load_all[j];  load_all[j]  = load_all[j+1];  load_all[j+1]  = tmpy;
      }
    }
  }

  // Calcular tabla de diferencia
  newtonDifferences(input_all, load_all, n_valid);

  // Mostrar coeficientes
  SerialUSB.println("\nCoeficientes de Newton (diferencias divididas):");
  for (int i = 0; i < n_valid; i++) {
    SerialUSB.print("a"); SerialUSB.print(i); SerialUSB.print(" = ");
    SerialUSB.println(TABLE[0][i], 6);
  }

  printNewtonPolynomial();
  // Probar una interpolación
  float test_x = 214.0;
  float est = newtonEval(input_all, n_valid, test_x);
  SerialUSB.print("\nEstimación en x="); SerialUSB.print(test_x);
  SerialUSB.print(" => "); SerialUSB.println(est, 4);
}

// ============================================================
// Busca x tal que evalInput(x) ≈ targetY
// Supone que evalInput(x) es una función monótonamente creciente
// ============================================================

float findXforY(float targetY, float x0, float y0, float step = 1.0,
                int maxExpand = 50, int maxIter = 60, float tol = 1e-4) {
  //  Determinar dirección de búsqueda
  float fx0 = y0 - targetY;
  float dir = (fx0 < 0) ? 1.0 : -1.0;  // si y0 < targetY, busca hacia la derecha

  float a = x0;
  float fa = fx0;
  float b = x0 + dir * step;
  float fb = evalInput(b) - targetY;

  // Expandir intervalo hasta acotar el objetivo
  int k = 0;
  while (fa * fb > 0 && k < maxExpand) {
    a = b;
    fa = fb;
    b = a + dir * step;
    fb = evalInput(b) - targetY;
    k++;
  }

  // Si no se logró acotar, devolver NaN
  if (fa * fb > 0) return NAN;

  // Bisección
  for (int i = 0; i < maxIter; i++) {
    float m  = 0.5f * (a + b);
    float fm = evalInput(m) - targetY;

    if (fabs(fm) < tol || fabs(b - a) < tol)
      return m;

    if (fa * fm <= 0) {
      b = m;
      fb = fm;
    } else {
      a = m;
      fa = fm;
    }
  }

  return 0.5f * (a + b); // última aproximación
}


volatile float load_input_to_extrapolate = 214;
#define load_goal 85.0
void loop() {
  float closer = findXforY(85.0,168.0,66.47,5.0);
  if (!isnan(closer)) {
    Serial.print("x ≈ "); Serial.println(closer, 4);
    Serial.print("evalInput(x) ≈ "); Serial.println(evalInput(closer), 4);
  } else {
    Serial.println("No se pudo acotar la solución.");
  }
}
