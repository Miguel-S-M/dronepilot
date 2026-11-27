// Biblioteca de componentes. TODOS os valores são ESTIMATIVAS DE CLASSE (não dados de fabricante);
// substituir por datasheets reais (com fonte) quando disponíveis. Unidades SI: kg, m, V, A.
export const parts = {
  frame: [ { id: 'f3', name: 'Frame 3" · 140 mm', wb: .14, mass: .045, maxProp: .0762, CdA: .004 },
           { id: 'f5', name: 'Frame 5" · 220 mm', wb: .22, mass: .12, maxProp: .127, CdA: .01 },
           { id: 'f7', name: 'Frame 7" · 300 mm', wb: .30, mass: .21, maxProp: .178, CdA: .02 } ],
  motor: [ { id: 'm1404', name: '1404 · 3800 KV', kv: 3800, mass: .016, imax: 12 },
           { id: 'm2306a', name: '2306 · 2400 KV', kv: 2400, mass: .034, imax: 35 },
           { id: 'm2306b', name: '2306 · 1700 KV', kv: 1700, mass: .034, imax: 40 },
           { id: 'm2807', name: '2807 · 1300 KV', kv: 1300, mass: .055, imax: 45 } ],
  prop:  [ { id: 'p3', name: 'Hélice 3" · 3x3', D: .0762, Ct: .12, Cq: .006, mass: .002 },
           { id: 'p5', name: 'Hélice 5" · 5x4.3', D: .127, Ct: .10, Cq: .005, mass: .004 },
           { id: 'p7', name: 'Hélice 7" · 7x4', D: .178, Ct: .09, Cq: .0045, mass: .008 } ],
  battery: [ { id: 'b4s1300', name: '4S · 1300 mAh', S: 4, mAh: 1300, mass: .16, C: 75, Rint: .018 },
             { id: 'b4s1500', name: '4S · 1500 mAh', S: 4, mAh: 1500, mass: .19, C: 75, Rint: .016 },
             { id: 'b6s1300', name: '6S · 1300 mAh', S: 6, mAh: 1300, mass: .22, C: 75, Rint: .022 },
             { id: 'b6s1800', name: '6S · 1800 mAh', S: 6, mAh: 1800, mass: .29, C: 75, Rint: .018 } ],
  esc:   [ { id: 'e35', name: 'ESC 4 em 1 · 35 A', mass: .015, imax: 35 },
           { id: 'e45', name: 'ESC 4 em 1 · 45 A', mass: .018, imax: 45 },
           { id: 'e60', name: 'ESC 4 em 1 · 60 A', mass: .024, imax: 60 } ],
  imu:   [ { id: 'imu1', name: 'IMU básica', mass: .003 }, { id: 'imu2', name: 'IMU de alta performance', mass: .004 } ],
  gps:   [ { id: 'gps0', name: 'Sem GPS', mass: 0 }, { id: 'gps1', name: 'GNSS multi-constelação', mass: .012 } ],
  baro:  [ { id: 'baro0', name: 'Sem barômetro', mass: 0 }, { id: 'baro1', name: 'Barômetro padrão', mass: .001 } ],
  mag:   [ { id: 'mag0', name: 'Sem magnetômetro', mass: 0 }, { id: 'mag1', name: 'Magnetômetro padrão', mass: .001 } ],
};
export const labels = { frame: 'Estrutura', motor: 'Motores', prop: 'Hélices', battery: 'Bateria', esc: 'ESC',
  imu: 'IMU', gps: 'GPS', baro: 'Barômetro', mag: 'Magnetômetro' };
