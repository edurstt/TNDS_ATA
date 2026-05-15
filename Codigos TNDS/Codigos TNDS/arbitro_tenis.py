import cv2
import numpy as np
from controller import Supervisor
import random
import math
import os
import webbrowser

# ==========================================
# EXTRA: RESOLUTION SETUP (For split-screen)
# ==========================================
try:
    import tkinter as tk
    root = tk.Tk()
    screen_w = root.winfo_screenwidth()
    screen_h = root.winfo_screenheight()
    root.destroy()
except:
    screen_w, screen_h = 1920, 1080

# ==========================================
# 1. INITIALIZATION
# ==========================================
robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

camara = robot.getDevice("camara_pista")
if camara:
    camara.enable(timestep)
    ancho_cam, alto_cam = camara.getWidth(), camara.getHeight()

nodo_pelota = robot.getFromDef("PELOTA")
nodo_tenista = robot.getFromDef("TENISTA") 
teclado = robot.getKeyboard()
teclado.enable(timestep)

# Variables de Estado Autónomo
tecla_bloqueada = False
serve_active = False
saque_exitoso = False 
let_registrado = False
punto_fijo_impacto = None 

# Variables del Minimapa
punto_bote_minimapa = None 
punto_red_minimapa = None 

# Variables de Gráfica
ancho_grafica, alto_grafica = 600, 300
historial_sensor = [0] * (ancho_grafica // 2)
pico_visual_restante = 0 

# Base de datos para el Reporte HTML
historial_saques = []

# Crear UNA sola ventana unificada
window_name = "TNDS GLOBAL DASHBOARD"
cv2.namedWindow(window_name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
cv2.moveWindow(window_name, 0, 0)

print("\n" + "="*50)
print("   🎾 TNDS AUTONOMOUS SYSTEM 🎾")
print("="*50)
print(" Waiting for umpire's call...")
print(" 👉 PRESS [SPACEBAR]: To Serve (Random Outcome)")
print(" 👉 PRESS [1]: To End Session & Generate Report (Hidden)")
print("="*50)

# ==========================================
# 2. MAIN SIMULATION LOOP
# ==========================================
while robot.step(timestep) != -1:
    tecla = teclado.getKey()
    
    # --- FINALIZAR Y GENERAR REPORTE (TECLA 1) ---
    if tecla == 49 or tecla == ord('1'):
        break # Rompe el bucle para ir a generar el HTML abajo del todo

    # --- DISPARO FÍSICO (ESPACIO) ---
    if tecla == 32 and not tecla_bloqueada: 
        if nodo_pelota:
            tecla_bloqueada = True
            
            serve_active = True
            saque_exitoso = False
            let_registrado = False
            punto_fijo_impacto = None
            punto_bote_minimapa = None 
            punto_red_minimapa = None 
            pico_visual_restante = 0
            
            posY = random.uniform(-1.5, 1.5)
            altura_impacto = 2.30
            
            if nodo_tenista:
                nodo_tenista.getField("translation").setSFVec3f([-13.8, posY, 1.35])
            
            nodo_pelota.setVelocity([0, 0, 0, 0, 0, 0])
            nodo_pelota.getField("translation").setSFVec3f([-13.3, posY, altura_impacto])
            nodo_pelota.resetPhysics()
            
            robot.step(timestep)
            
            # DECISIÓN OCULTA: 45% LET, 55% Saque Limpio (Equilibrio perfecto de 3/4 saques)
            hidden_mode = 2 if random.random() < 0.45 else 1
            
            if hidden_mode == 1:
                vX, vZ = random.uniform(34.0, 39.0), random.uniform(-1.0, 0.5)
            else:
                # LET: Rango ampliado de altura (0.5 a 1.5) para tener saques muy altos y medios
                # vX mantenido en un margen seguro para evitar que atraviese la red (Tunneling)
                vX = random.uniform(23.8, 25.5)
                vZ = random.uniform(0.5, 1.5) 
            
            v_kmh = (math.sqrt(vX**2 + vZ**2)) * 3.6
            
            # Guardamos el inicio del saque en nuestra base de datos
            historial_saques.append({
                "id": len(historial_saques) + 1,
                "speed": v_kmh,
                "type": "PENDING...",
                "x": 0.0,
                "y": 0.0
            })
            
            nodo_pelota.setVelocity([vX, 0, vZ, 0, 0, 0])

    if tecla == -1: 
        tecla_bloqueada = False

    # ==========================================
    # 3. AUDITORÍA FÍSICA AUTÓNOMA
    # ==========================================
    contactos = nodo_pelota.getContactPoints() if nodo_pelota else []
    
    for c in contactos:
        if serve_active:
            # LET EN LA RED (Aseguramos que la Z sea mayor a 0.2 para no confundirlo con el suelo)
            if -1.5 < c.point[0] < 1.5 and c.point[2] > 0.2 and not let_registrado:
                let_registrado = True
                pico_visual_restante = 5 
                punto_red_minimapa = (0.0, c.point[1])
                
                # Actualizar base de datos
                if historial_saques:
                    historial_saques[-1]["type"] = "LET"
                    historial_saques[-1]["x"] = 0.0
                    historial_saques[-1]["y"] = c.point[1]

            # BOTE EN EL SUELO (Aseguramos que la Z sea menor a 0.2, es decir, el piso)
            if (c.point[0] >= 1.0 or c.point[0] <= -1.0) and c.point[2] < 0.2 and punto_bote_minimapa is None:
                punto_bote_minimapa = (c.point[0], c.point[1]) 
                serve_active = False 
                
                if not let_registrado:
                    saque_exitoso = True
                    # Actualizar base de datos si fue limpio
                    if historial_saques:
                        historial_saques[-1]["type"] = "CLEAN"
                        historial_saques[-1]["x"] = c.point[0]
                        historial_saques[-1]["y"] = c.point[1]
                else:
                    # Si fue un LET que luego botó, actualizamos sus coordenadas de bote final
                    if historial_saques:
                        historial_saques[-1]["x"] = c.point[0]
                        historial_saques[-1]["y"] = c.point[1]

    # ==========================================
    # 4. MONITOR 1: TELEMETRY GRAPH
    # ==========================================
    if pico_visual_restante > 0:
        valor_grafica = 1.0  
        pico_visual_restante -= 1
    else:
        valor_grafica = 0.0  

    historial_sensor.append(valor_grafica)
    historial_sensor.pop(0)
    
    graph = np.zeros((alto_grafica, ancho_grafica, 3), dtype=np.uint8)
    cv2.line(graph, (0, alto_grafica - 50), (ancho_grafica, alto_grafica - 50), (0, 100, 0), 1)
    
    for i in range(len(historial_sensor)-1):
        y1 = int(alto_grafica - 50 - (historial_sensor[i] * 200))
        y2 = int(alto_grafica - 50 - (historial_sensor[i+1] * 200))
        color_linea = (0, 0, 255) if historial_sensor[i] > 0 else (0, 255, 255)
        cv2.line(graph, (i*2, y1), ((i+1)*2, y2), color_linea, 2)
        
    cv2.putText(graph, "MONITOR 1: NET SENSOR (0 = Clean | 1 = LET)", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # ==========================================
    # 5. MONITOR 2: COURT CAMERA
    # ==========================================
    frame = np.zeros((500, 1200, 3), dtype=np.uint8) 
    if camara:
        img = camara.getImage()
        if img:
            frame = np.frombuffer(img, np.uint8).reshape((alto_cam, ancho_cam, 4))[:,:,:3].copy()
            
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, np.array([20, 100, 100]), np.array([80, 255, 255]))
            cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            px, py = None, None
            if cnts:
                c_max = max(cnts, key=cv2.contourArea)
                M = cv2.moments(c_max)
                if M["m00"] != 0:
                    px, py = int(M["m10"]/M["m00"]), int(M["m01"]/M["m00"])

            if let_registrado and punto_fijo_impacto is None:
                if px is not None:
                    punto_fijo_impacto = (px, py)
                else:
                    punto_fijo_impacto = (ancho_cam // 2, alto_cam // 2)

            if serve_active:
                msg, col = "SERVE IN FLIGHT...", (0, 255, 255)
            elif let_registrado:
                if punto_fijo_impacto:
                    cv2.circle(frame, punto_fijo_impacto, 8, (0, 0, 255), -1)
                    cv2.circle(frame, punto_fijo_impacto, 10, (255, 255, 255), 2)
                msg, col = "LET DETECTED ON NET", (0, 0, 255)
            elif saque_exitoso:
                msg, col = "CLEAN SERVE", (0, 255, 0)
            else:
                msg, col = "TNDS SYSTEM: READY", (200, 200, 200)

            cv2.putText(frame, "MONITOR 2: NET CAMERA", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            cv2.putText(frame, msg, (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)

    # ==========================================
    # 6. MONITOR 3: AERIAL MINIMAP
    # ==========================================
    minimapa = np.full((300, 600, 3), (90, 130, 90), dtype=np.uint8) 
    
    cv2.rectangle(minimapa, (50, 40), (550, 260), (255, 255, 255), 2) 
    cv2.line(minimapa, (300, 20), (300, 280), (150, 150, 150), 3)     
    cv2.line(minimapa, (160, 40), (160, 260), (255, 255, 255), 2)     
    cv2.line(minimapa, (440, 40), (440, 260), (255, 255, 255), 2)     
    cv2.line(minimapa, (160, 150), (440, 150), (255, 255, 255), 2)    
    
    if punto_bote_minimapa:
        wx, wy = punto_bote_minimapa
        pixel_x = int((wx / 11.885) * 250 + 300)
        pixel_y = int((-wy / 5.485) * 110 + 150)
        
        cv2.circle(minimapa, (pixel_x, pixel_y), 6, (0, 255, 255), -1) 
        cv2.circle(minimapa, (pixel_x, pixel_y), 8, (0, 0, 0), 1)
        
        texto_coordenadas = f"X: {wx:.2f}m, Y: {wy:.2f}m"
        text_x = pixel_x + 15
        text_y = pixel_y - 10
        if text_x > 460: text_x = pixel_x - 130
        if text_y < 20: text_y = pixel_y + 20
        cv2.putText(minimapa, texto_coordenadas, (text_x, text_y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

    if punto_red_minimapa:
        wx, wy = punto_red_minimapa
        pixel_x = 300 
        pixel_y = int((-wy / 5.485) * 110 + 150)
        
        cv2.circle(minimapa, (pixel_x, pixel_y), 6, (0, 0, 255), -1) 
        cv2.circle(minimapa, (pixel_x, pixel_y), 8, (255, 255, 255), 1)
        cv2.putText(minimapa, "LET", (pixel_x + 15, pixel_y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

    cv2.putText(minimapa, "MONITOR 3: AERIAL MAP", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # ==========================================
    # 7. UNIFICACIÓN DEL DASHBOARD
    # ==========================================
    frame_ancho = cv2.resize(frame, (1200, 500))
    panel_inferior = np.hstack((graph, minimapa))
    dashboard_final = np.vstack((frame_ancho, panel_inferior))
    
    mitad_pantalla = screen_w // 2
    escala = mitad_pantalla / 1200.0
    altura_escalada = int(800 * escala)
    
    dashboard_escalado = cv2.resize(dashboard_final, (mitad_pantalla, altura_escalada), interpolation=cv2.INTER_AREA)
    cv2.imshow(window_name, dashboard_escalado)
    
    if cv2.waitKey(1) in [27, ord('q')]:
        break


# ==========================================
# 8. GENERADOR DE REPORTE HTML (AL SALIR)
# ==========================================
cv2.destroyAllWindows()
print("\n" + "*"*50)
print(" 📊 GENERATING FINAL AUDIT REPORT...")
print("*"*50)

# Cálculos estadísticos
total_saques = len(historial_saques)
saques_limpios = sum(1 for s in historial_saques if s['type'] == 'CLEAN')
saques_let = sum(1 for s in historial_saques if s['type'] == 'LET')
velocidades = [s['speed'] for s in historial_saques]

max_speed = max(velocidades) if velocidades else 0.0
avg_speed = (sum(velocidades) / len(velocidades)) if velocidades else 0.0

# Crear las filas de la tabla en HTML
filas_tabla = ""
for s in historial_saques:
    color_tipo = "#00ff00" if s['type'] == 'CLEAN' else "#ff3333" if s['type'] == 'LET' else "#aaaaaa"
    filas_tabla += f"""
    <tr>
        <td>#{s['id']}</td>
        <td style='color: {color_tipo}; font-weight: bold;'>{s['type']}</td>
        <td>{s['speed']:.1f} km/h</td>
        <td>X: {s['x']:.2f}m | Y: {s['y']:.2f}m</td>
    </tr>
    """

# Estructura del HTML (Estilo Dashboard Oscuro)
html_content = f"""
<!DOCTYPE html>
<html>
<head>
    <meta charset='utf-8'>
    <title>TNDS Final Audit Report</title>
    <style>
        body {{ background-color: #121212; color: #ffffff; font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; padding: 40px; }}
        h1 {{ border-bottom: 2px solid #00ffcc; padding-bottom: 10px; color: #00ffcc; }}
        .stats-container {{ display: flex; gap: 20px; margin-bottom: 30px; }}
        .stat-box {{ background-color: #1e1e1e; padding: 20px; border-radius: 8px; flex: 1; text-align: center; border: 1px solid #333; }}
        .stat-value {{ font-size: 28px; font-weight: bold; margin-top: 10px; color: #00ffcc; }}
        table {{ width: 100%; border-collapse: collapse; margin-top: 20px; }}
        th, td {{ padding: 15px; text-align: left; border-bottom: 1px solid #333; }}
        th {{ background-color: #1e1e1e; color: #aaaaaa; }}
        tr:hover {{ background-color: #2a2a2a; }}
    </style>
</head>
<body>
    <h1>🎾 TNDS: FINAL SESSION AUDIT REPORT</h1>
    
    <div class='stats-container'>
        <div class='stat-box'>
            <div>TOTAL SERVES</div>
            <div class='stat-value'>{total_saques}</div>
        </div>
        <div class='stat-box'>
            <div>CLEAN SERVES</div>
            <div class='stat-value' style='color: #00ff00;'>{saques_limpios}</div>
        </div>
        <div class='stat-box'>
            <div>LET SERVES</div>
            <div class='stat-value' style='color: #ff3333;'>{saques_let}</div>
        </div>
        <div class='stat-box'>
            <div>MAX SPEED</div>
            <div class='stat-value' style='color: #ffaa00;'>{max_speed:.1f} km/h</div>
        </div>
        <div class='stat-box'>
            <div>AVG SPEED</div>
            <div class='stat-value' style='color: #00aaff;'>{avg_speed:.1f} km/h</div>
        </div>
    </div>

    <h2>SERVE BY SERVE BREAKDOWN</h2>
    <table>
        <thead>
            <tr>
                <th>Serve ID</th>
                <th>Outcome</th>
                <th>Initial Speed</th>
                <th>Final Impact Coords</th>
            </tr>
        </thead>
        <tbody>
            {filas_tabla}
        </tbody>
    </table>
</body>
</html>
"""

# Guardar el archivo y abrirlo en el navegador
file_path = os.path.abspath("TNDS_Audit_Report.html")
with open(file_path, "w", encoding="utf-8") as file:
    file.write(html_content)

print(f"✅ Report successfully generated at: {file_path}")
webbrowser.open('file://' + file_path)