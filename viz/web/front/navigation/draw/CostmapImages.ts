/** costmap 을 그림으로. 받은 장마다 한 번 만든다 */
export class CostmapImages {
  private readonly made = new WeakMap<SrfViz.Grid, HTMLCanvasElement>();

  constructor(private readonly document: Document) {}

  /** 떼어 줘도 도는 함수: host.draw 와 다른 플러그인 (api) 이 받는다 */
  readonly of = (grid: SrfViz.Grid) => {
    if (!grid.width || !grid.height) return null;
    if (!this.made.has(grid)) this.made.set(grid, this.paint(grid));
    return this.made.get(grid)!;
  };

  private paint(grid: SrfViz.Grid) {
    const image = this.document.createElement('canvas');
    image.width = grid.width;
    image.height = grid.height;
    const imageContext = image.getContext('2d')!;
    const imageData = imageContext.createImageData(grid.width, grid.height);
    const pixels = imageData.data;
    // Qt Viz의 costmap_color()와 같은 팔레트:
    //   -1 unknown(회청록) / 0 free(투명) / 1..98 blue→red / 99 inscribed(cyan) / 100 lethal(magenta)
    for (let index = 0; index < grid.data.length; ++index) {
      const value = grid.data[index];
      const offset = index * 4;
      let r = 0, g = 0, b = 0, a = 0;
      if (value < 0) {
        r = 90; g = 120; b = 120; a = 80;
      } else if (value === 0) {
        a = 0;
      } else if (value >= 100) {
        r = 255; b = 255; a = 225;
      } else if (value === 99) {
        g = 255; b = 255; a = 220;
      } else {
        const t = value / 99;
        r = Math.round(255 * t);
        b = Math.round(255 * (1 - t));
        a = 190;
      }
      pixels[offset] = r; pixels[offset + 1] = g; pixels[offset + 2] = b; pixels[offset + 3] = a;
    }
    imageContext.putImageData(imageData, 0, 0);
    return image;
  }
}
