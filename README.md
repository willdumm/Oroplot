# Oroplot

Offline outdoor maps that work together with photos. Oroplot finds where a landscape photo was taken from
and which way it points, using an elevation model, so that maps can be drawn onto the photo and points in
the photo found on the map (monoplotting).

The engine and a web demo work today. The mobile app is in its first trials.

- `terrain-core/`: the engine, in Rust: elevation tiles, skylines, camera pose, and a command-line tool
- `web/`: the web demo, at [monoplot.dummthings.dev](https://monoplot.dummthings.dev). It runs the engine in the browser
- `docs/methods.md`: how the engine works, and why

## Build

```bash
nix develop path:./nix
cd terrain-core && cargo test --workspace
```

`web/build.sh` builds the web demo.

## License

Oroplot is licensed under the [GNU Affero General Public License v3.0](LICENSE), or any later version. A
[commercial license](COMMERCIAL_LICENSE.md) is available for organizations that can't meet its terms.
The libraries in `web/static/vendor/` keep their own licenses, which are beside them.

### Contributing

Contributions are welcome. This project uses a [Contributor License Agreement](CLA.md), and a bot will ask you
to sign it on your first pull request. You keep ownership of your work, and allow the maintainer to distribute it under both
the AGPL and the commercial license.
