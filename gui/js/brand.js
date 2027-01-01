// Rotorflight's wordmark for what is painted on a canvas: the canopy, the mat, the banners.
export const GRAPHITE = "#191d20";
export const BLUE = "#007cc7";

const picture = async (svg) => {
  const image = new Image();
  image.src = URL.createObjectURL(new Blob([svg], { type: "image/svg+xml" }));
  await image.decode();
  return image;
};

// In its colours for dark ground, and all white for coloured paint. Ready once loadBrand() is.
export const wordmark = { colours: null, white: null };

export async function loadBrand() {
  const answer = await fetch("brand/wordmark.svg");
  const svg = await answer.text();
  wordmark.colours = await picture(svg);
  wordmark.white = await picture(svg.replaceAll(BLUE, "#ffffff"));
}

// Centred on (x, y).
export function drawWordmark(c, image, x, y, width) {
  const height = width * 5.01567 / 44.53373;
  c.drawImage(image, x - width / 2, y - height / 2, width, height);
}
