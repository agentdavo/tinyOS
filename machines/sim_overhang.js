// A rigid arm maps unit force to (force, moment) = (1, L).
// The work-conjugate displacement at the tip is quadratic in L.
(function () {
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
