# Detección individual de un objeto (botella / basura plástica) en el frame de cámara
string label
float32 confidence
# Centro normalizado respecto al centro de la imagen: [-1.0 izq/arriba .. +1.0 der/abajo]
float32 cx_norm
float32 cy_norm
# Tamaño normalizado del bounding box respecto al ancho/alto de la imagen [0.0 .. 1.0]
float32 width_norm
float32 height_norm
# Estimaciones geométricas aproximadas (-1.0 si no aplica)
float32 distance_m
# Ángulo horizontal estimado en radianes (+ babor/izquierda, - estribor/derecha)
float32 bearing_rad
