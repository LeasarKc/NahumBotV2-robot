# Migración a ROS 2 — NahumBotV2 (USV Recolector de Basura Plástica)

Esta carpeta contiene toda la documentación viva y el plan paso a paso para migrar **NahumBotV2** desde su arquitectura monolítica actual en FastAPI (`src/`) hacia una arquitectura modular en **ROS 2** corriendo en Docker sobre **Raspberry Pi 5**.

> **Propósito:** Permitir que tanto el desarrollador como cualquier agente de IA pueda retomar el proyecto en una sesión nueva **sin depender del historial de chats anteriores**.

---

## Archivos en esta carpeta

| Archivo | Propósito | Cuándo leerlo |
| :--- | :--- | :--- |
| [01-PLAN-IMPLEMENTACION.md](./01-PLAN-IMPLEMENTACION.md) | Checklist paso a paso por fases (Fase 0 a Fase 5) con estado `[x]` / `[ ]` y criterios de verificación. | **Siempre al iniciar y al terminar una sesión.** |
| [02-ARQUITECTURA-Y-CONTRATOS.md](./02-ARQUITECTURA-Y-CONTRATOS.md) | Especificación de paquetes, nodos, tópicos, servicios, acciones, TF2, FSM del coordinador y mapeo con el código legacy. | Al diseñar o implementar cualquier nodo, mensaje o puente. |
| [03-CONSIDERACIONES-AGENTES.md](./03-CONSIDERACIONES-AGENTES.md) | Reglas críticas para agentes: desarrollo en PC Windows vs despliegue en Raspberry Pi 5 (Docker), pinout, seguridad de ESCs, simulación y convenciones. | **Obligatorio antes de escribir o modificar código.** |
| [04-INSTRUCCIONES-USUARIO.md](./04-INSTRUCCIONES-USUARIO.md) | Comandos exactos que debe ejecutar el usuario en el PC o en la Raspberry Pi 5 tras cada avance, con checkboxes de seguimiento. | **Actualizar siempre que el usuario deba compilar, configurar o probar algo.** |
| [05-DECISIONES-HARDWARE-Y-SOFTWARE.md](./05-DECISIONES-HARDWARE-Y-SOFTWARE.md) | Registro vivo de hardware específico, opciones evaluadas, elección resaltada y nivel de certeza (**Definitivo**, **Casi Seguro**, **Considerado**) por módulo, incluyendo modelos de IA. | Al evaluar, elegir o cambiar hardware o modelos de IA. |

---

## Protocolo para agentes al iniciar una nueva sesión

1. Leer `03-CONSIDERACIONES-AGENTES.md` para respetar las restricciones de hardware, Docker y desarrollo multiplataforma (PC Windows ↔ Raspberry Pi 5).
2. Revisar `01-PLAN-IMPLEMENTACION.md` para identificar la primera tarea pendiente (`- [ ]`).
3. Consultar `02-ARQUITECTURA-Y-CONTRATOS.md` para mantener nombres consistentes de paquetes, nodos, tópicos, servicios y acciones.
4. Al completar una tarea o fase, **marcar los checkboxes correspondientes (`- [x]`)** en `01-PLAN-IMPLEMENTACION.md`, anotar decisiones técnicas relevantes en su tabla de registro y **actualizar `04-INSTRUCCIONES-USUARIO.md`** con los comandos exactos que el usuario deba ejecutar en la Raspberry Pi 5 o en el PC.
