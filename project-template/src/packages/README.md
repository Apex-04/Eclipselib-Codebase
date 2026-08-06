src/packages is where you can write your own custom code to either overwrite some of the behavior of eclipselib or add other packages you may need

as for src/packages/eclipse, That is the main package folder for eclipselib for the rewrite. Why the rewrite, many function in eclipselib took shortcuts and didn't follow the high standard of code I generally uphold for myself, as such a year of tech-debt later the last itteration is largely unreadable and unusable

for any packages you add the mod statement to add it to the project tree, this allows `rust_analyzer` to see it, simply in the mod.rs in this folder add
```rust
pub mod your_package_name
``` 
Small tidbit with this, it uses the old pre-2018 mod structure, this was to ensure the packages were self contained. that means that your package will also need a mod.rs. you can see how I did this in the eclipselib package included