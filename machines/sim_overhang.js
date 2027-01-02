// A rigid arm maps unit force to (force, moment) = (1, L).
// The work-conjugate displacement at the tip is quadratic in L.
(function () {
  const trial = document.getElementById("bearingTrial");
  const {linear, quadratic, packs: options} = JSON.parse(trial.dataset.study);
  const select = trial.querySelector("select");
  const cells = trial.querySelectorAll("tbody td");
  function compare() {
    const pack = options[select.selectedIndex];
    const series = (k, rate) => 1 / (1/k + 1/rate);
    [linear, quadratic].forEach((frame, row) => {
      frame.forEach((k,i) => {
        cells[4*row+i+1].textContent = series(k, i===2 ? pack.along : pack.side).toFixed(2);
      });
    });
    const soft = quadratic.slice(0,2).map(k => series(k,pack.side75).toFixed(2));
    trial.querySelector("output").textContent =
      "At 75% bearing rates, quadratic X / Y falls to " + soft.join(" / ") +
      " N/µm. Stationary shaft mode at nominal rates ≈ " + Math.round(pack.modeHz) + " Hz.";
  }
  select.addEventListener("change", compare);
  compare();

  const study = document.getElementById("projectionStudy");
  const slider = study.querySelector("input");
  const output = study.querySelector("output");
  const packs = JSON.parse(study.dataset.rates);
  function update() {
    const q = Number(slider.value) / 30;
    const [current, previous] = packs.map(rates => {
      const [a, b, c] = rates.map(rate => 1 / rate);
      return (1 / (a + q * (b - a) + q * (q - 1) * (c - 2 * b + a) / 2)).toFixed(2);
    });
    output.textContent = slider.value + " mm · " + current + " N/µm now · " + previous + " N/µm previously";
  }
  slider.addEventListener("input", update);
  update();
})();
