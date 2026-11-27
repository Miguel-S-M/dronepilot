# Drone Simulator (web)
Abra `index.html` por um servidor (ex.: `python -m http.server`) ou publique no GitHub Pages (Settings > Pages > branch main).
Testes da física: `node --test tests/physics.test.mjs` (Node 18+). Validação independente: `Validation/rigid_body_reference.py`.
Parâmetros marcados [EST] em `src/quad.js` são estimativas, não dados de componentes reais.

Configurador: abra `configurator.html`, escolha os componentes e clique em *Voar*; o simulador lê a escolha do navegador (localStorage).
