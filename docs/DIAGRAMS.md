# Diagram Authoring Guide

Use Mermaid for documentation diagrams. Mermaid renders directly in GitHub,
VS Code, and Markdown viewers that support Mermaid.

## Add a diagram

Place the diagram in the relevant Markdown file:

```markdown
```mermaid
flowchart LR
    HOST[Development host] --> PI[Raspberry Pi]
    PI --> ROS[ROS 2 container]
```
```

Keep diagrams focused on one idea: workflow, data flow, process boundaries,
or a hierarchy. Link to detailed tables or source files for values.

## Diagram types

| Type | Mermaid opening | Use |
|---|---|---|
| Workflow | `flowchart LR` | Host/Pi and build/deploy paths |
| Data flow | `flowchart LR` | Publishers, consumers, and topics |
| Hierarchy | `flowchart TD` | TF trees and ownership |
| Sequence | `sequenceDiagram` | Startup and network events |
| Class | `classDiagram` | Software relationships |

## Style

- Use short labels.
- Expand an abbreviation in its first use.
- Prefer 5-12 nodes per diagram.
- Label important transports or topics.
- Split complex behavior into separate diagrams.

## Existing diagrams

| Page | Diagram |
|---|---|
| `docs/architecture.md` | System, topic data flow, and TF tree |
| `docs/02-system-design.md` | Primary runtime graph |
| `docs/01-getting-started.md` | Build-to-robot workflow |
| `docs/build-flash-use.md` | Host/Pi build and deployment |
| `README.md` | Repository workflow |
| `ros2/README.md` | Development-host and Pi deployment |
