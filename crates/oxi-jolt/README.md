# oxi-jolt

Safe Rust bindings to Jolt Physics for rigid bodies, character controllers, vehicles,
ragdolls and soft bodies. This crate re-exports [oxijolt](https://crates.io/crates/oxijolt)
under the Rust name `oxi_jolt`. It forwards the same Cargo features, including `prebuilt`
by default. If you already use `oxijolt`, keep it. You only need one dependency.

```toml
[dependencies]
oxi-jolt = "2"
```

```rust
use oxi_jolt::prelude::*;

fn main() -> oxi_jolt::error::Result<()> {
    let mut world = PhysicsWorld::new(WorldSettings::default())?;
    let sphere = Shape::new_sphere(0.5)?;
    world.create_body(&sphere, &BodySettings::new_dynamic())?;
    world.step(1.0 / 60.0)?;
    Ok(())
}
```

See the [API reference](https://docs.rs/oxijolt/2/oxijolt/) and
[examples](https://github.com/pockerhead/oxijolt/tree/main/crates/oxijolt/examples).
In examples written for `oxijolt`, replace `oxijolt::` with `oxi_jolt::`.
