// Chassi quadrúpede para 4 pernas Perfect Leg (2L + 2R) — paramétrico.
// Interface: disco ICR-007 (Ø24,7×6 mm) com 4 inserts M3 em quadrado de
// 8,49 mm (PCD Ø12,0), medido no STL upstream. O eixo hip roll é
// longitudinal (x); cada perna parafusa num bulkhead transversal em x=±hip_x.
// Imprimir em PLA, base para baixo, sem suporte (bulkheads verticais finos
// podem pedir suporte leve). Peça única 190×116 mm cabe em mesa 220×220.

body_l = 190;      // comprimento (x)
body_w = 116;      // largura (y)
body_h = 48;       // altura das paredes/bulkheads (z)
wall = 3.2;        // espessura de parede
base_t = 3.2;      // espessura da base
hip_x = 70;        // bulkheads dos quadris em x = ±hip_x
hip_z = 30;        // altura do eixo roll acima da base do chassi
disc_d = 26;       // rebaixo para o disco ICR-007 (Ø24,7 + folga)
pattern = 8.49;    // quadrado dos 4 inserts M3 do ICR-007
screw_d = 3.4;     // furo passante M3
batt_l = 75; batt_w = 35; batt_h = 18;   // LiPo 2S 850 mAh (aprox.)
esp_l = 55; esp_w = 28;                  // ESP32 devkit (aprox.)
cable_slot_w = 10; // rasgos do barramento TTL nas laterais

module bulkhead() {
    // placa transversal com rebaixo do disco e 4 furos, dos dois lados (L/R)
    difference() {
        translate([-wall/2, -body_w/2, 0]) cube([wall, body_w, body_h]);
        for (sy = [-1, 1]) {
            // rebaixo circular do disco
            translate([0, sy*(body_w/2 - 14), hip_z]) rotate([0, 90, 0])
                cylinder(h = wall + 2, d = disc_d, center = true, $fn = 48);
            // 4 furos M3 no padrão do ICR-007 (plano y-z)
            for (dy = [-pattern/2, pattern/2], dz = [-pattern/2, pattern/2])
                translate([0, sy*(body_w/2 - 14) + dy, hip_z + dz])
                    rotate([0, 90, 0])
                    cylinder(h = wall + 2, d = screw_d, center = true, $fn = 24);
        }
        // janela central de alívio/passagem de cabos
        translate([0, 0, body_h/2]) cube([wall + 2, 44, 26], center = true);
    }
}

module chassis() {
    difference() {
        union() {
            // base
            translate([-body_l/2, -body_w/2, 0]) cube([body_l, body_w, base_t]);
            // paredes laterais baixas (rigidez + guia de cabos)
            for (sy = [-1, 1])
                translate([-body_l/2, sy*(body_w/2 - wall/2) - wall/2, 0])
                    cube([body_l, wall, 16]);
            // bulkheads dos quadris
            for (sx = [-1, 1]) translate([sx*hip_x, 0, 0]) bulkhead();
            // bandeja da bateria (centro, entre os bulkheads)
            for (sy = [-1, 1])
                translate([-batt_l/2, sy*(batt_w/2 + 1.5) - 1.5, base_t])
                    cube([batt_l, 3, batt_h]);
            // postes do ESP32 (topo da bateria, 4x M2.5)
            for (dx = [-esp_l/2 + 4, esp_l/2 - 4], dy = [-esp_w/2 + 4, esp_w/2 - 4])
                translate([dx, dy, base_t]) cylinder(h = batt_h + 6, d = 6, $fn = 24);
        }
        // rasgos laterais do barramento TTL (um por perna)
        for (sx = [-1, 1], sy = [-1, 1])
            translate([sx*hip_x, sy*body_w/2, 10])
                cube([cable_slot_w, wall + 4, 8], center = true);
        // furos dos postes do ESP32
        for (dx = [-esp_l/2 + 4, esp_l/2 - 4], dy = [-esp_w/2 + 4, esp_w/2 - 4])
            translate([dx, dy, base_t + batt_h]) cylinder(h = 8, d = 2.7, $fn = 16);
        // alívios de massa na base
        for (dx = [-45, 0, 45])
            translate([dx, 0, -1]) cylinder(h = base_t + 2, d = 22, $fn = 32);
    }
}

module cover() {
    // tampa superior simples com respiro; parafusa nos bulkheads (4x M3)
    difference() {
        translate([-body_l/2 + 6, -body_w/2 + 6, 0])
            cube([body_l - 12, body_w - 12, 2.4]);
        for (dx = [-60, -30, 0, 30, 60])
            translate([dx, 0, -1]) cube([14, 40, 5], center = true);
    }
}

chassis();
// translate([0, 0, body_h + 10]) cover();  // descomentar para exportar a tampa
